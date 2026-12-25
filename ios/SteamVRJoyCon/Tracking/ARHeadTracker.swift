import ARKit
import Vision
import simd

final class ARHeadTracker: NSObject, ARSessionDelegate {
    private let session = ARSession()
    private var lastGoodPos = SIMD3<Float>(0.0, 1.45, 0.0)

    private let visionQueue = DispatchQueue(label: "com.customvr.vision.hands", qos: .userInteractive)
    private let handLock = NSLock()
    private var isProcessingHands = false
    private var frameCounter: UInt64 = 0
    private var hadHandsLastPass = false
    private var stickAnchors: [SIMD3<Float>?] = [nil, nil]

    private lazy var handPoseRequest: VNDetectHumanHandPoseRequest = {
        let req = VNDetectHumanHandPoseRequest()
        req.maximumHandCount = 2
        return req
    }()

    func start() {
        guard ARWorldTrackingConfiguration.isSupported else { return }
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity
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

        // Procesa Hand Tracking con Apple Vision a ~30 FPS sin bloquear ARKit 60 FPS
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
        let intrinsics = frame.camera.intrinsics
        let imgRes = frame.camera.imageResolution

        visionQueue.async { [weak self] in
            guard let self = self else { return }
            defer {
                self.handLock.lock()
                self.isProcessingHands = false
                self.handLock.unlock()
            }
            self.processVisionHands(pixelBuffer: pixelBuffer, intrinsics: intrinsics, imageResolution: imgRes)
        }
    }

    private func processVisionHands(
        pixelBuffer: CVPixelBuffer,
        intrinsics: simd_float3x3,
        imageResolution: CGSize
    ) {
        let handler = VNImageRequestHandler(cvPixelBuffer: pixelBuffer, orientation: .up, options: [:])
        do {
            try handler.perform([handPoseRequest])
        } catch {
            return
        }

        let observations = handPoseRequest.results ?? []
        if observations.isEmpty {
            if hadHandsLastPass {
                hadHandsLastPass = false
                stickAnchors = [nil, nil]
                var zeroL = [Float](repeating: 0, count: 31)
                var zeroR = [Float](repeating: 0, count: 31)
                zeroL[3] = 1.0
                zeroR[3] = 1.0
                ios_client_send_hands(false, &zeroL, 0, 0, false, &zeroR, 0, 0)
            }
            return
        }

        var leftTracked = false
        var rightTracked = false
        var leftFloats = [Float](repeating: 0, count: 31)
        var rightFloats = [Float](repeating: 0, count: 31)
        leftFloats[3] = 1.0
        rightFloats[3] = 1.0
        var leftButtons: UInt8 = 0
        var rightButtons: UInt8 = 0
        var leftConf: UInt8 = 0
        var rightConf: UInt8 = 0

        let imgW = Float(max(imageResolution.width, 1.0))
        let imgH = Float(max(imageResolution.height, 1.0))
        let fx = max(intrinsics.columns.0.x, 400.0)
        let fy = max(intrinsics.columns.1.y, 400.0)
        let cx = intrinsics.columns.2.x > 0 ? intrinsics.columns.2.x : imgW * 0.5
        let cy = intrinsics.columns.2.y > 0 ? intrinsics.columns.2.y : imgH * 0.5

        for obs in observations where obs.confidence >= 0.35 {
            guard let pts = try? obs.recognizedPoints(.all),
                  let wristPt = pts[.wrist], wristPt.confidence > 0.2 else {
                continue
            }

            let isRight: Bool
            if #available(iOS 15.0, *) {
                switch obs.chirality {
                case .right: isRight = true
                case .left: isRight = false
                default: isRight = wristPt.location.x >= 0.5
                }
            } else {
                isRight = wristPt.location.x >= 0.5
            }

            if isRight && rightTracked { continue }
            if !isRight && leftTracked { continue }

            let handIdx = isRight ? 1 : 0
            if let extracted = extractHandFeatures(
                pts: pts,
                isRight: isRight,
                handIdx: handIdx,
                imgW: imgW,
                imgH: imgH,
                fx: fx,
                fy: fy,
                cx: cx,
                cy: cy,
                obsConfidence: obs.confidence
            ) {
                if isRight {
                    rightTracked = true
                    rightFloats = extracted.floats
                    rightButtons = extracted.buttons
                    rightConf = extracted.confidence
                } else {
                    leftTracked = true
                    leftFloats = extracted.floats
                    leftButtons = extracted.buttons
                    leftConf = extracted.confidence
                }
            }
        }

        if leftTracked || rightTracked {
            hadHandsLastPass = true
            ios_client_send_hands(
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
            ios_client_send_hands(false, &leftFloats, 0, 0, false, &rightFloats, 0, 0)
        }
    }

    private func extractHandFeatures(
        pts: [VNHumanHandPoseObservation.JointName: VNRecognizedPoint],
        isRight: Bool,
        handIdx: Int,
        imgW: Float,
        imgH: Float,
        fx: Float,
        fy: Float,
        cx: Float,
        cy: Float,
        obsConfidence: VNConfidence
    ) -> (floats: [Float], buttons: UInt8, confidence: UInt8)? {
        func pxPoint(_ name: VNHumanHandPoseObservation.JointName) -> SIMD2<Float>? {
            guard let p = pts[name], p.confidence > 0.15 else { return nil }
            // Vision: origen abajo-izquierda -> convertimos a píxeles de imagen
            return SIMD2<Float>(Float(p.location.x) * imgW, (1.0 - Float(p.location.y)) * imgH)
        }

        guard let w2 = pxPoint(.wrist),
              let iMcp2 = pxPoint(.indexMCP),
              let mMcp2 = pxPoint(.middleMCP),
              let pMcp2 = pxPoint(.littleMCP) else {
            return nil
        }

        // Estimación métrica de profundidad Z a partir del triángulo rígido de la palma (~8.5 cm reales)
        let d1 = simd_distance(w2, iMcp2)
        let d2 = simd_distance(w2, pMcp2)
        let d3 = simd_distance(iMcp2, pMcp2)
        let palmSpanPx = max((d1 + d2 + d3) / 3.0, 18.0)
        let depthM = min(max((0.084 * fx) / palmSpanPx, 0.18), 0.85)

        func unproject(_ uv: SIMD2<Float>) -> SIMD3<Float> {
            let x = ((uv.x - cx) / fx) * depthM
            let y = ((cy - uv.y) / fy) * depthM
            return SIMD3<Float>(x, y, -depthM)
        }

        let wrist3 = unproject(w2)
        let iMcp3 = unproject(iMcp2)
        let mMcp3 = unproject(mMcp2)
        let pMcp3 = unproject(pMcp2)

        // Orientación 3D de la muñeca alineada al marco neutro OpenVR (handshake pose:
        // dedos hacia -Z_ctrl, pulgar/índice hacia +Y_ctrl, X_ctrl = Y_ctrl x Z_ctrl)
        let forwardDir = simd_length(mMcp3 - wrist3) > 1e-4 ? simd_normalize(mMcp3 - wrist3) : SIMD3<Float>(0, 0, -1)
        let zCtrl = -forwardDir
        let upRaw = iMcp3 - pMcp3
        let upProj = upRaw - simd_dot(upRaw, zCtrl) * zCtrl
        let yCtrl = simd_length(upProj) > 1e-4 ? simd_normalize(upProj) : SIMD3<Float>(0, 1, 0)
        let xCtrl = simd_normalize(simd_cross(yCtrl, zCtrl))
        let rotMat = simd_float3x3(columns: (xCtrl, yCtrl, zCtrl))
        let wristQuat = simd_normalize(simd_quatf(rotMat))
        // Compensa el offset interno de 15 cm del hueso wrist de OpenVR para que rote sobre tu muñeca real
        let ctrlOrigin = wrist3 - zCtrl * 0.15

        // Flexión articular por falange (15 ángulos)
        let chains: [[VNHumanHandPoseObservation.JointName]] = [
            [.wrist, .thumbCMC, .thumbMP, .thumbIP, .thumbTip],
            [.wrist, .indexMCP, .indexPIP, .indexDIP, .indexTip],
            [.wrist, .middleMCP, .middlePIP, .middleDIP, .middleTip],
            [.wrist, .ringMCP, .ringPIP, .ringDIP, .ringTip],
            [.wrist, .littleMCP, .littlePIP, .littleDIP, .littleTip]
        ]

        var curls = [Float](repeating: 0.1, count: 15)
        for (fIdx, chain) in chains.enumerated() {
            let p3 = chain.map { pxPoint($0).map(unproject) }
            for j in 0..<3 {
                if let a = p3[j], let b = p3[j + 1], let c = p3[j + 2] {
                    let v1 = b - a
                    let v2 = c - b
                    let l1 = simd_length(v1)
                    let l2 = simd_length(v2)
                    if l1 > 1e-4 && l2 > 1e-4 {
                        let cosAng = min(max(simd_dot(v1 / l1, v2 / l2), -1.0), 1.0)
                        let angle = acos(cosAng)
                        let maxBend: Float = (fIdx == 0) ? 1.05 : 1.45
                        curls[fIdx * 3 + j] = min(max((angle - 0.08) / maxBend, 0.0), 1.0)
                    }
                }
            }
        }

        // Gestos de pellizco y agarre
        let thumbTip = pxPoint(.thumbTip).map(unproject)
        let indexTip = pxPoint(.indexTip).map(unproject)
        let middleTip = pxPoint(.middleTip).map(unproject)
        let ringTip = pxPoint(.ringTip).map(unproject)
        let littleTip = pxPoint(.littleTip).map(unproject)

        var trigger: Float = 0.0
        if let tt = thumbTip, let it = indexTip {
            let d = simd_distance(tt, it)
            trigger = min(max((0.055 - d) / 0.033, 0.0), 1.0)
        }

        let grip = min(max((curls[6] + curls[7] + curls[9] + curls[10] + curls[12] + curls[13]) / 6.0, 0.0), 1.0)

        var buttons: UInt8 = 0
        if let tt = thumbTip, let rt = ringTip, simd_distance(tt, rt) < 0.026 {
            buttons |= 1 << 0 // A / X
        }
        if let tt = thumbTip, let lt = littleTip, simd_distance(tt, lt) < 0.026 {
            buttons |= 1 << 1 // B / Y
        }

        var stickX: Float = 0.0
        var stickY: Float = 0.0
        if let tt = thumbTip, let mt = middleTip, simd_distance(tt, mt) < 0.027 {
            if let anchor = stickAnchors[handIdx] {
                let delta = wrist3 - anchor
                stickX = min(max(delta.x / 0.08, -1.0), 1.0)
                stickY = min(max(-delta.z / 0.08, -1.0), 1.0)
            } else {
                stickAnchors[handIdx] = wrist3
            }
        } else {
            stickAnchors[handIdx] = nil
        }

        var out = [Float](repeating: 0.0, count: 31)
        out[0] = ctrlOrigin.x
        out[1] = ctrlOrigin.y
        out[2] = ctrlOrigin.z
        out[3] = wristQuat.real
        out[4] = wristQuat.imag.x
        out[5] = wristQuat.imag.y
        out[6] = wristQuat.imag.z
        for k in 0..<15 {
            out[7 + k] = curls[k]
        }
        // Splays 22..27 quedan en 0.0 por defecto en vista monocular rápida
        out[27] = stickX
        out[28] = stickY
        out[29] = trigger
        out[30] = grip

        let confByte = UInt8(min(max(Int(obsConfidence * 255.0), 1), 255))
        return (out, buttons, confByte)
    }
}
