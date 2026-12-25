import UIKit
import CoreImage
import ARKit
import Vision
import simd
#if canImport(MediaPipeTasksVision)
import MediaPipeTasksVision
#endif

/// Seguimiento 6DoF de cabeza (ARKit) + Seguimiento 3D de manos en iPhone:
/// - Profundidad métrica real mediante **LiDAR (`smoothedSceneDepth` / `sceneDepth`)** cuando el iPhone lo incluye,
///   o ajuste **3D-2D PnP / cuerda máxima de palma invariante al escorzo** cuando no hay LiDAR.
/// - Articulación 3D real por falange mediante **`MediaPipeTasksVision` v1.5.0 (`HandLandmarker` `worldLandmarks`)**
///   para evitar el aplastamiento 2D cuando un dedo se dobla hacia el lente, con respaldo `Vision` + reconstrucción 3D.
final class ARHeadTracker: NSObject, ARSessionDelegate {
    private let session = ARSession()
    private var lastGoodPos = SIMD3<Float>(0.0, 1.45, 0.0)
    private var lidarEnabled = false

    private let handQueue = DispatchQueue(label: "com.customvr.hands3d", qos: .userInteractive)
    private let handLock = NSLock()
    private var isProcessingHands = false
    private var frameCounter: UInt64 = 0
    private var hadHandsLastPass = false
    private var lastMpTimestampMs: Int = -1
    private var stickAnchors: [SIMD3<Float>?] = [nil, nil]
    private var lastWristCam: [SIMD3<Float>?] = [nil, nil]
    private var lastWristTimeUs: [UInt64] = [0, 0]
    private let rigidPalmIndices: [Int] = [0, 1, 5, 9, 13, 17]

    // Conversor GPU rápido de YCbCr (420f de ARKit) -> 32BGRA escalado (requerido por MPImage de MediaPipe)
    private let ciContext = CIContext(options: [.cacheIntermediates: false])
    private var reusableBgraBuffer: CVPixelBuffer?
    private var bgraWidth: Int = 0
    private var bgraHeight: Int = 0

    private let neutralSplays: [Float] = [-0.58, -0.20, 0.0, 0.17, 0.34]
    private let palmChordsMeters: [(Int, Int, Float)] = [
        (0, 5, 0.088),
        (0, 9, 0.086),
        (0, 17, 0.080),
        (5, 17, 0.074)
    ]
    private let fingerChains: [[Int]] = [
        [0, 1, 2, 3, 4],
        [0, 5, 6, 7, 8],
        [0, 9, 10, 11, 12],
        [0, 13, 14, 15, 16],
        [0, 17, 18, 19, 20]
    ]

    #if canImport(MediaPipeTasksVision)
    private lazy var mpLandmarker: HandLandmarker? = {
        let modelPath = Bundle.main.path(forResource: "hand_landmarker", ofType: "task")
            ?? Bundle.main.path(forResource: "hand_landmarker", ofType: "task", inDirectory: "Resources")
        guard let resolvedPath = modelPath else {
            return nil
        }

        let preferredDelegate: Delegate = Delegate.isNPUAvailable ? .npu : .gpu
        let fastBase = BaseOptions(modelAssetPath: resolvedPath, delegate: preferredDelegate)
        let fastOpts = HandLandmarkerOptions(
            baseOptions: fastBase,
            runningMode: .video,
            numHands: 2,
            minHandDetectionConfidence: 0.65,
            minHandPresenceConfidence: 0.60,
            minTrackingConfidence: 0.55
        )
        if let accelerated = try? HandLandmarker(options: fastOpts) {
            return accelerated
        }

        let cpuBase = BaseOptions(modelAssetPath: resolvedPath, delegate: .cpu)
        let cpuOpts = HandLandmarkerOptions(
            baseOptions: cpuBase,
            runningMode: .video,
            numHands: 2,
            minHandDetectionConfidence: 0.65,
            minHandPresenceConfidence: 0.60,
            minTrackingConfidence: 0.55
        )
        return try? HandLandmarker(options: cpuOpts)
    }()
    #endif

    private lazy var visionFallbackRequest: VNDetectHumanHandPoseRequest = {
        let req = VNDetectHumanHandPoseRequest()
        req.maximumHandCount = 2
        return req
    }()

    func start() {
        guard ARWorldTrackingConfiguration.isSupported else { return }
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity

        if ARWorldTrackingConfiguration.supportsFrameSemantics(.smoothedSceneDepth) {
            config.frameSemantics.insert(.smoothedSceneDepth)
            lidarEnabled = true
        } else if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            config.frameSemantics.insert(.sceneDepth)
            lidarEnabled = true
        } else {
            lidarEnabled = false
        }

        session.delegate = self
        session.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    func stop() {
        session.pause()
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let t = frame.camera.transform
        let q = simd_quatf(t)

        if case .normal = frame.camera.trackingState {
            lastGoodPos = SIMD3<Float>(t.columns.3.x, t.columns.3.y + 1.45, t.columns.3.z)
        }

        ios_client_send_pose(
            Double(lastGoodPos.x),
            Double(lastGoodPos.y),
            Double(lastGoodPos.z),
            Double(q.real),
            Double(q.imag.x),
            Double(q.imag.y),
            Double(q.imag.z)
        )

        frameCounter &+= 1
        guard frameCounter % 2 == 0 else { return }

        handLock.lock()
        if isProcessingHands {
            handLock.unlock()
            return
        }
        isProcessingHands = true
        handLock.unlock()

        let pixelBuffer = frame.capturedImage
        let depthBuffer = (frame.smoothedSceneDepth ?? frame.sceneDepth)?.depthMap
        let intrinsics = frame.camera.intrinsics
        let imgRes = frame.camera.imageResolution
        let tsUs = UInt64(frame.timestamp * 1_000_000.0)

        handQueue.async { [weak self] in
            guard let self = self else { return }
            defer {
                self.handLock.lock()
                self.isProcessingHands = false
                self.handLock.unlock()
            }
            self.processHandsFrame(
                pixelBuffer: pixelBuffer,
                depthBuffer: depthBuffer,
                intrinsics: intrinsics,
                imageResolution: imgRes,
                timestampUs: tsUs
            )
        }
    }

    /// Convierte el buffer YCbCr 420f de ARKit a un `CVPixelBuffer` `32BGRA` de 640px de ancho para `MPImage`.
    private func makeBgraBufferForMediaPipe(from srcBuffer: CVPixelBuffer) -> CVPixelBuffer? {
        if CVPixelBufferGetPixelFormatType(srcBuffer) == kCVPixelFormatType_32BGRA {
            return srcBuffer
        }
        let srcW = CVPixelBufferGetWidth(srcBuffer)
        let srcH = CVPixelBufferGetHeight(srcBuffer)
        guard srcW > 0 && srcH > 0 else { return nil }

        let targetW = min(srcW, 640)
        let scale = CGFloat(targetW) / CGFloat(srcW)
        let targetH = max(240, Int(round(CGFloat(srcH) * scale)))

        if reusableBgraBuffer == nil || bgraWidth != targetW || bgraHeight != targetH {
            var newBuf: CVPixelBuffer?
            let attrs: [CFString: Any] = [
                kCVPixelBufferCGImageCompatibilityKey: true,
                kCVPixelBufferCGBitmapContextCompatibilityKey: true,
                kCVPixelBufferMetalCompatibilityKey: true,
                kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary
            ]
            let status = CVPixelBufferCreate(
                kCFAllocatorDefault,
                targetW,
                targetH,
                kCVPixelFormatType_32BGRA,
                attrs as CFDictionary,
                &newBuf
            )
            guard status == kCVReturnSuccess, let created = newBuf else {
                return nil
            }
            reusableBgraBuffer = created
            bgraWidth = targetW
            bgraHeight = targetH
        }

        guard let dstBuffer = reusableBgraBuffer else { return nil }
        let ciImg = CIImage(cvPixelBuffer: srcBuffer).transformed(by: CGAffineTransform(scaleX: scale, y: scale))
        ciContext.render(ciImg, to: dstBuffer)
        return dstBuffer
    }

    private func sampleLiDARDepth(depthMap: CVPixelBuffer?, normU: Float, normV: Float) -> Float? {
        guard let depthMap = depthMap else { return nil }
        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(depthMap, .readOnly) }

        guard let base = CVPixelBufferGetBaseAddress(depthMap) else { return nil }
        let w = CVPixelBufferGetWidth(depthMap)
        let h = CVPixelBufferGetHeight(depthMap)
        let strideFloats = CVPixelBufferGetBytesPerRow(depthMap) / MemoryLayout<Float>.size
        let ptr = base.assumingMemoryBound(to: Float.self)

        let cx = min(max(Int(round(normU * Float(w - 1))), 1), max(1, w - 2))
        let cy = min(max(Int(round(normV * Float(h - 1))), 1), max(1, h - 2))

        var samples: [Float] = []
        samples.reserveCapacity(9)
        for dy in -1...1 {
            for dx in -1...1 {
                let d = ptr[(cy + dy) * strideFloats + (cx + dx)]
                if d.isFinite && d >= 0.12 && d <= 1.35 {
                    samples.append(d)
                }
            }
        }
        guard !samples.isEmpty else { return nil }
        samples.sort()
        return samples[samples.count / 2]
    }

    private func estimateWristCameraPosition(
        norm2D: [SIMD2<Float>],
        world3D: [SIMD3<Float>],
        depthMap: CVPixelBuffer?,
        imgW: Float,
        imgH: Float,
        fx: Float,
        fy: Float,
        cx: Float,
        cy: Float
    ) -> (wristCam: SIMD3<Float>, depthQuality: Float, usedLiDAR: Bool) {
        let u0 = norm2D[0].x * imgW
        let v0 = norm2D[0].y * imgH
        let rx0 = (u0 - cx) / fx
        let ry0 = (cy - v0) / fy

        // 1. LiDAR directo
        let palmCenterU = (norm2D[0].x + norm2D[5].x + norm2D[9].x + norm2D[17].x) * 0.25
        let palmCenterV = (norm2D[0].y + norm2D[5].y + norm2D[9].y + norm2D[17].y) * 0.25
        if let dPalm = sampleLiDARDepth(depthMap: depthMap, normU: palmCenterU, normV: palmCenterV)
            ?? sampleLiDARDepth(depthMap: depthMap, normU: norm2D[0].x, normV: norm2D[0].y) {
            let dzWrist = world3D[0].z - (world3D[0].z + world3D[5].z + world3D[9].z + world3D[17].z) * 0.25
            let zWrist = min(max(dPalm + dzWrist, 0.14), 1.30)
            return (SIMD3<Float>(rx0 * zWrist, ry0 * zWrist, -zWrist), 1.0, true)
        }

        // 2. PnP métrico 3D-2D sobre el núcleo rígido de la palma [0,1,5,9,13,17] (inmune a dedos sobre Joy-Con)
        var num: Float = 0.0
        var den: Float = 0.0
        let wRef = world3D[0]
        for i in rigidPalmIndices where i < min(norm2D.count, world3D.count) {
            if i == 0 { continue }
            let ui = (norm2D[i].x * imgW - cx) / fx
            let vi = (norm2D[i].y * imgH - cy) / fy
            let rel = world3D[i] - wRef
            let du = ui - rx0
            let dv = vi + ry0
            let rhsX = rel.x - ui * rel.z
            let rhsY = rel.y - vi * rel.z
            num += du * rhsX + dv * rhsY
            den += du * du + dv * dv
        }

        if den > 1e-4 {
            let zPnp = num / den
            if zPnp.isFinite && zPnp >= 0.15 && zPnp <= 1.25 {
                return (SIMD3<Float>(rx0 * zPnp, ry0 * zPnp, -zPnp), 0.85, false)
            }
        }

        // 3. Cuerda máxima normalizada de la palma (invariante al escorzo)
        var maxPxPerMeter: Float = 45.0
        for (ia, ib, realMeters) in palmChordsMeters {
            let pa = SIMD2<Float>(norm2D[ia].x * imgW, norm2D[ia].y * imgH)
            let pb = SIMD2<Float>(norm2D[ib].x * imgW, norm2D[ib].y * imgH)
            let distPx = simd_distance(pa, pb)
            maxPxPerMeter = max(maxPxPerMeter, distPx / realMeters)
        }
        let zChord = min(max(fx / maxPxPerMeter, 0.16), 1.25)
        return (SIMD3<Float>(rx0 * zChord, ry0 * zChord, -zChord), 0.55, false)
    }

    private func buildPacketHandFrom3D(
        norm2D: [SIMD2<Float>],
        worldMP3D: [SIMD3<Float>],
        isRight: Bool,
        handIdx: Int,
        confidenceScore: Float,
        depthBuffer: CVPixelBuffer?,
        imgW: Float,
        imgH: Float,
        fx: Float,
        fy: Float,
        cx: Float,
        cy: Float
    ) -> (floats: [Float], buttons: UInt8, confidence: UInt8, usedLiDAR: Bool) {
        let (wristCam, depthQuality, usedLiDAR) = estimateWristCameraPosition(
            norm2D: norm2D,
            world3D: worldMP3D,
            depthMap: depthBuffer,
            imgW: imgW,
            imgH: imgH,
            fx: fx,
            fy: fy,
            cx: cx,
            cy: cy
        )

        let w0 = worldMP3D[0]
        let ptsCam: [SIMD3<Float>] = worldMP3D.map { p in
            let rel = p - w0
            return wristCam + SIMD3<Float>(rel.x, -rel.y, -rel.z)
        }

        let fwdVec = ptsCam[9] - ptsCam[0]
        let fwd = simd_length(fwdVec) > 1e-4 ? simd_normalize(fwdVec) : SIMD3<Float>(0, 0, -1)
        let zCtrl = -fwd
        let upRaw = ptsCam[5] - ptsCam[17]
        let upProj = upRaw - simd_dot(upRaw, zCtrl) * zCtrl
        let yCtrl = simd_length(upProj) > 1e-4 ? simd_normalize(upProj) : SIMD3<Float>(0, 1, 0)
        let xCtrl = simd_normalize(simd_cross(yCtrl, zCtrl))
        let yOrtho = simd_normalize(simd_cross(zCtrl, xCtrl))
        let rotMat = simd_float3x3(columns: (xCtrl, yOrtho, zCtrl))
        let wristQuat = simd_normalize(simd_quatf(rotMat))

        // Enviamos `wristCam` pura (el pivote de 15 cm se aplica en Rust usando el IMU a 200 Hz si hay Joy-Con)
        let wristDepth = max(-wristCam.z, 0.12)
        let rayUV = SIMD2<Float>(wristCam.x / wristDepth, wristCam.y / wristDepth)

        let pCross = simd_cross(ptsCam[5] - ptsCam[0], ptsCam[17] - ptsCam[0])
        let palmNormal = simd_length(pCross) > 1e-5 ? simd_normalize(pCross) : SIMD3<Float>(0, 0, 1)
        let viewDir = simd_length(wristCam) > 1e-4 ? simd_normalize(wristCam) : SIMD3<Float>(0, 0, -1)
        let palmViewCos = min(max(abs(simd_dot(palmNormal, viewDir)), 0.05), 1.0)

        var curls = [Float](repeating: 0.0, count: 15)
        for (fIdx, chain) in fingerChains.enumerated() {
            for j in 0..<3 {
                let v1 = ptsCam[chain[j + 1]] - ptsCam[chain[j]]
                let v2 = ptsCam[chain[j + 2]] - ptsCam[chain[j + 1]]
                let l1 = simd_length(v1)
                let l2 = simd_length(v2)
                if l1 > 1e-5 && l2 > 1e-5 {
                    let cosA = min(max(simd_dot(v1 / l1, v2 / l2), -1.0), 1.0)
                    let ang = acos(cosA)
                    let minA: Float = (fIdx == 0) ? (j > 0 ? 0.08 : 0.15) : 0.10
                    let spanA: Float = (fIdx == 0) ? (j > 0 ? 0.85 : 0.65) : 1.42
                    curls[fIdx * 3 + j] = min(max((ang - minA) / spanA, 0.0), 1.0)
                }
            }
        }

        var splays = [Float](repeating: 0.0, count: 5)
        for (fIdx, chain) in fingerChains.enumerated() {
            let mcp = chain[1]
            let pip = (fIdx > 0) ? chain[2] : chain[3]
            let fDir = ptsCam[pip] - ptsCam[mcp]
            let compFwd = simd_dot(fDir, fwd)
            let compLat = simd_dot(fDir, -yOrtho)
            if abs(compFwd) > 1e-4 || abs(compLat) > 1e-4 {
                let latAngle = atan2(compLat, max(compFwd, 1e-3))
                let delta = latAngle - neutralSplays[fIdx]
                splays[fIdx] = min(max(-delta / 0.35, -1.0), 1.0)
            }
        }

        let thumbTip = ptsCam[4]
        let indexTip = ptsCam[8]
        let middleTip = ptsCam[12]
        let ringTip = ptsCam[16]
        let pinkyTip = ptsCam[20]

        let distIndex = simd_distance(thumbTip, indexTip)
        let trigger = min(max((0.058 - distIndex) / 0.034, 0.0), 1.0)
        let gripRaw = (curls[6] + curls[7] + curls[9] + curls[10] + curls[12] + curls[13]) / 6.0
        let grip = min(max((gripRaw - 0.18) / 0.68, 0.0), 1.0)

        var buttons: UInt8 = 0
        if grip < 0.78 {
            if simd_distance(thumbTip, ringTip) < 0.025 { buttons |= 1 << 0 }
            if simd_distance(thumbTip, pinkyTip) < 0.025 { buttons |= 1 << 1 }
        }

        var stickX: Float = 0.0
        var stickY: Float = 0.0
        if grip < 0.78 && simd_distance(thumbTip, middleTip) < 0.027 {
            if let anchor = stickAnchors[handIdx] {
                let delta = wristCam - anchor
                stickX = min(max(delta.x / 0.075, -1.0), 1.0)
                stickY = min(max(-delta.z / 0.075, -1.0), 1.0)
            } else {
                stickAnchors[handIdx] = wristCam
            }
        } else {
            stickAnchors[handIdx] = nil
        }

        var out = [Float](repeating: 0.0, count: 35)
        out[0] = wristCam.x
        out[1] = wristCam.y
        out[2] = wristCam.z
        out[3] = wristQuat.real
        out[4] = wristQuat.imag.x
        out[5] = wristQuat.imag.y
        out[6] = wristQuat.imag.z
        out[7] = rayUV.x
        out[8] = rayUV.y
        out[9] = palmViewCos
        out[10] = depthQuality
        for k in 0..<15 { out[11 + k] = curls[k] }
        for k in 0..<5 { out[26 + k] = splays[k] }
        out[31] = stickX
        out[32] = stickY
        out[33] = trigger
        out[34] = grip

        let confByte = UInt8(min(max(Int(confidenceScore * 255.0), 1), 255))
        return (out, buttons, confByte, usedLiDAR)
    }

    private func processHandsFrame(
        pixelBuffer: CVPixelBuffer,
        depthBuffer: CVPixelBuffer?,
        intrinsics: simd_float3x3,
        imageResolution: CGSize,
        timestampUs: UInt64
    ) {
        let imgW = Float(max(imageResolution.width, 1.0))
        let imgH = Float(max(imageResolution.height, 1.0))
        let fx = max(intrinsics.columns.0.x, 400.0)
        let fy = max(intrinsics.columns.1.y, 400.0)
        let cx = intrinsics.columns.2.x > 0 ? intrinsics.columns.2.x : imgW * 0.5
        let cy = intrinsics.columns.2.y > 0 ? intrinsics.columns.2.y : imgH * 0.5

        var leftTracked = false
        var rightTracked = false
        var leftFloats = [Float](repeating: 0, count: 35)
        var rightFloats = [Float](repeating: 0, count: 35)
        leftFloats[3] = 1.0
        rightFloats[3] = 1.0
        var leftButtons: UInt8 = 0
        var rightButtons: UInt8 = 0
        var leftConf: UInt8 = 0
        var rightConf: UInt8 = 0
        var anyLiDAR = false

        #if canImport(MediaPipeTasksVision)
        if let landmarker = mpLandmarker,
           let bgraBuf = makeBgraBufferForMediaPipe(from: pixelBuffer),
           let mpImg = try? MPImage(pixelBuffer: bgraBuf, orientation: .up) {
            var tsMs = Int(timestampUs / 1000)
            if tsMs <= lastMpTimestampMs {
                tsMs = lastMpTimestampMs + 1
            }
            lastMpTimestampMs = tsMs

            if let res = try? landmarker.detect(videoFrame: mpImg, timestampInMilliseconds: tsMs) {
                struct MpCandidate {
                    let norm2D: [SIMD2<Float>]
                    let world3D: [SIMD3<Float>]
                    let wristApproxX: Float
                    let mpIsRight: Bool
                    let score: Float
                }

                var cands: [MpCandidate] = []
                for i in 0..<min(res.landmarks.count, res.worldLandmarks.count) {
                    let lms2D = res.landmarks[i]
                    let lms3D = res.worldLandmarks[i]
                    guard lms2D.count >= 21 && lms3D.count >= 21 else { continue }
                    let catName = res.handedness[i].first?.categoryName ?? ""
                    let score = res.handedness[i].first?.score ?? 0.8
                    guard score >= 0.50 else { continue }

                    let norm2D = lms2D.map { SIMD2<Float>($0.x, $0.y) }
                    let world3D = lms3D.map { SIMD3<Float>($0.x, $0.y, $0.z) }
                    // En la cámara TRASERA del iPhone (vista en 1ª persona desde la frente),
                    // la mano derecha física está a la derecha de la imagen y MediaPipe la etiqueta "Right".
                    let mpIsRight = (catName == "Right")
                    let approxX = ((norm2D[0].x * imgW - cx) / fx) * 0.42
                    cands.append(
                        MpCandidate(
                            norm2D: norm2D,
                            world3D: world3D,
                            wristApproxX: approxX,
                            mpIsRight: mpIsRight,
                            score: score
                        )
                    )
                }

                cands.sort { $0.score > $1.score }
                if cands.count > 2 { cands = Array(cands.prefix(2)) }
                if cands.count == 2 && abs(cands[0].wristApproxX - cands[1].wristApproxX) < 0.06 {
                    cands.removeLast()
                }

                let leftRecent = (timestampUs > lastWristTimeUs[0])
                    && (timestampUs - lastWristTimeUs[0] < 280_000)
                    && (lastWristCam[0] != nil)
                let rightRecent = (timestampUs > lastWristTimeUs[1])
                    && (timestampUs - lastWristTimeUs[1] < 280_000)
                    && (lastWristCam[1] != nil)

                var assigned: [(isRight: Bool, cand: MpCandidate)] = []
                if cands.count == 2 {
                    if leftRecent, rightRecent, let pl = lastWristCam[0], let pr = lastWristCam[1] {
                        let costDirect = abs(cands[0].wristApproxX - pl.x) + abs(cands[1].wristApproxX - pr.x)
                        let costSwap = abs(cands[1].wristApproxX - pl.x) + abs(cands[0].wristApproxX - pr.x)
                        if costDirect <= costSwap {
                            assigned = [(false, cands[0]), (true, cands[1])]
                        } else {
                            assigned = [(false, cands[1]), (true, cands[0])]
                        }
                    } else if cands[0].wristApproxX <= cands[1].wristApproxX {
                        assigned = [(false, cands[0]), (true, cands[1])]
                    } else {
                        assigned = [(false, cands[1]), (true, cands[0])]
                    }
                } else if let only = cands.first {
                    let dl = leftRecent ? abs(only.wristApproxX - (lastWristCam[0]?.x ?? 0)) : 999.0
                    let dr = rightRecent ? abs(only.wristApproxX - (lastWristCam[1]?.x ?? 0)) : 999.0
                    let isRight: Bool
                    if dl < 0.14 && dl + 0.07 < dr {
                        isRight = false
                    } else if dr < 0.14 && dr + 0.07 < dl {
                        isRight = true
                    } else if abs(only.wristApproxX) > 0.05 {
                        isRight = only.wristApproxX > 0.0
                    } else {
                        isRight = only.mpIsRight
                    }
                    assigned = [(isRight, only)]
                }

                for item in assigned {
                    let isRight = item.isRight
                    let cand = item.cand
                    let built = buildPacketHandFrom3D(
                        norm2D: cand.norm2D,
                        worldMP3D: cand.world3D,
                        isRight: isRight,
                        handIdx: isRight ? 1 : 0,
                        confidenceScore: cand.score,
                        depthBuffer: depthBuffer,
                        imgW: imgW,
                        imgH: imgH,
                        fx: fx,
                        fy: fy,
                        cx: cx,
                        cy: cy
                    )
                    let wristOut = SIMD3<Float>(built.floats[0], built.floats[1], built.floats[2])
                    let slotIdx = isRight ? 1 : 0
                    lastWristCam[slotIdx] = wristOut
                    lastWristTimeUs[slotIdx] = timestampUs
                    anyLiDAR = anyLiDAR || built.usedLiDAR
                    if isRight {
                        rightTracked = true
                        rightFloats = built.floats
                        rightButtons = built.buttons
                        rightConf = built.confidence
                    } else {
                        leftTracked = true
                        leftFloats = built.floats
                        leftButtons = built.buttons
                        leftConf = built.confidence
                    }
                }

                emitOrClearHands(
                    timestampUs: timestampUs,
                    hasLiDAR: anyLiDAR || lidarEnabled,
                    leftTracked: leftTracked,
                    leftFloats: &leftFloats,
                    leftButtons: leftButtons,
                    leftConf: leftConf,
                    rightTracked: rightTracked,
                    rightFloats: &rightFloats,
                    rightButtons: rightButtons,
                    rightConf: rightConf
                )
                return
            }
        }
        #endif

        // Respaldo con Vision + reconstrucción 3D de escorzo anatómico por segmento óseo
        let handler = VNImageRequestHandler(cvPixelBuffer: pixelBuffer, orientation: .up, options: [:])
        guard (try? handler.perform([visionFallbackRequest])) != nil else { return }
        let observations = visionFallbackRequest.results ?? []

        let orderedNames: [VNHumanHandPoseObservation.JointName] = [
            .wrist,
            .thumbCMC, .thumbMP, .thumbIP, .thumbTip,
            .indexMCP, .indexPIP, .indexDIP, .indexTip,
            .middleMCP, .middlePIP, .middleDIP, .middleTip,
            .ringMCP, .ringPIP, .ringDIP, .ringTip,
            .littleMCP, .littlePIP, .littleDIP, .littleTip
        ]
        let segLengths: [[Float]] = [
            [0.036, 0.038, 0.031, 0.026],
            [0.088, 0.042, 0.026, 0.020],
            [0.086, 0.045, 0.029, 0.021],
            [0.082, 0.041, 0.027, 0.020],
            [0.078, 0.033, 0.021, 0.018]
        ]

        for obs in observations where obs.confidence >= 0.35 {
            guard let pts = try? obs.recognizedPoints(.all),
                  let wPt = pts[.wrist], wPt.confidence > 0.2 else { continue }

            let isRight: Bool
            if #available(iOS 15.0, *) {
                switch obs.chirality {
                case .right: isRight = true
                case .left: isRight = false
                default: isRight = wPt.location.x >= 0.5
                }
            } else {
                isRight = wPt.location.x >= 0.5
            }
            if isRight && rightTracked { continue }
            if !isRight && leftTracked { continue }

            var norm2D = [SIMD2<Float>](repeating: SIMD2<Float>(0.5, 0.5), count: 21)
            var validCount = 0
            for (k, jName) in orderedNames.enumerated() {
                if let p = pts[jName], p.confidence > 0.12 {
                    norm2D[k] = SIMD2<Float>(Float(p.location.x), 1.0 - Float(p.location.y))
                    validCount += 1
                }
            }
            guard validCount >= 14 else { continue }

            var maxPxPerM: Float = 45.0
            for (ia, ib, realM) in palmChordsMeters {
                let dPx = simd_distance(
                    SIMD2<Float>(norm2D[ia].x * imgW, norm2D[ia].y * imgH),
                    SIMD2<Float>(norm2D[ib].x * imgW, norm2D[ib].y * imgH)
                )
                maxPxPerM = max(maxPxPerM, dPx / realM)
            }

            var synth3D = [SIMD3<Float>](repeating: .zero, count: 21)
            for (fIdx, chain) in fingerChains.enumerated() {
                for s in 0..<4 {
                    let iA = chain[s]
                    let iB = chain[s + 1]
                    let dx = (norm2D[iB].x - norm2D[iA].x) * imgW / maxPxPerM
                    let dy = (norm2D[iB].y - norm2D[iA].y) * imgH / maxPxPerM
                    let len3D = segLengths[fIdx][s]
                    let dzMag = sqrt(max(0.0, len3D * len3D - dx * dx - dy * dy))
                    let dzSign: Float = (s == 0) ? 0.25 : 1.0
                    synth3D[iB] = synth3D[iA] + SIMD3<Float>(dx, dy, dzMag * dzSign)
                }
            }

            let built = buildPacketHandFrom3D(
                norm2D: norm2D,
                worldMP3D: synth3D,
                isRight: isRight,
                handIdx: isRight ? 1 : 0,
                confidenceScore: obs.confidence,
                depthBuffer: depthBuffer,
                imgW: imgW,
                imgH: imgH,
                fx: fx,
                fy: fy,
                cx: cx,
                cy: cy
            )
            anyLiDAR = anyLiDAR || built.usedLiDAR
            if isRight {
                rightTracked = true
                rightFloats = built.floats
                rightButtons = built.buttons
                rightConf = built.confidence
            } else {
                leftTracked = true
                leftFloats = built.floats
                leftButtons = built.buttons
                leftConf = built.confidence
            }
        }

        emitOrClearHands(
            timestampUs: timestampUs,
            hasLiDAR: anyLiDAR || lidarEnabled,
            leftTracked: leftTracked,
            leftFloats: &leftFloats,
            leftButtons: leftButtons,
            leftConf: leftConf,
            rightTracked: rightTracked,
            rightFloats: &rightFloats,
            rightButtons: rightButtons,
            rightConf: rightConf
        )
    }

    private func emitOrClearHands(
        timestampUs: UInt64,
        hasLiDAR: Bool,
        leftTracked: Bool,
        leftFloats: inout [Float],
        leftButtons: UInt8,
        leftConf: UInt8,
        rightTracked: Bool,
        rightFloats: inout [Float],
        rightButtons: UInt8,
        rightConf: UInt8
    ) {
        if leftTracked || rightTracked {
            hadHandsLastPass = true
            ios_client_send_hands_v2(
                timestampUs,
                hasLiDAR,
                leftTracked,
                &leftFloats,
                leftButtons,
                leftConf,
                rightTracked,
                &rightFloats,
                rightButtons,
                rightConf
            )
        } else if hadHandsLastPass {
            hadHandsLastPass = false
            stickAnchors = [nil, nil]
            ios_client_send_hands_v2(timestampUs, hasLiDAR, false, &leftFloats, 0, 0, false, &rightFloats, 0, 0)
        }
    }
}
