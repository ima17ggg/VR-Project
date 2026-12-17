import Foundation
import VideoToolbox
import CoreVideo
import CoreMedia

final class HardwareDecoder {
    static let shared = HardwareDecoder()

    private var session: VTDecompressionSession?
    private var formatDesc: CMVideoFormatDescription?
    private var spsData: Data?
    private var ppsData: Data?

    var onDecodedBuffer: ((CVPixelBuffer) -> Void)?

    private init() {}

    func decodeAnnexBFrame(ptr: UnsafePointer<UInt8>, length: Int) {
        let data = Data(bytes: ptr, count: length)
        let nalus = splitAnnexBNalus(data)

        var avccPayload = Data()
        var paramsChanged = false

        for nalu in nalus where !nalu.isEmpty {
            let nalType = nalu[0] & 0x1F
            switch nalType {
            case 7: // SPS
                if spsData != nalu {
                    spsData = nalu
                    paramsChanged = true
                }
            case 8: // PPS
                if ppsData != nalu {
                    ppsData = nalu
                    paramsChanged = true
                }
            case 1, 5: // Non-IDR Slice (1) o IDR Keyframe Slice (5)
                var lenBE = UInt32(nalu.count).bigEndian
                withUnsafeBytes(of: &lenBE) { avccPayload.append(contentsOf: $0) }
                avccPayload.append(nalu)
            default:
                break
            }
        }

        if paramsChanged || session == nil {
            reconfigureSessionIfReady()
        }

        guard let activeSession = session,
              let activeFormat = formatDesc,
              !avccPayload.isEmpty else {
            return
        }

        decodeAVCC(payload: avccPayload, session: activeSession, formatDesc: activeFormat)
    }

    private func reconfigureSessionIfReady() {
        guard let sps = spsData, let pps = ppsData else { return }

        if let existing = session {
            VTDecompressionSessionInvalidate(existing)
            session = nil
            formatDesc = nil
        }

        sps.withUnsafeBytes { spsRaw in
            pps.withUnsafeBytes { ppsRaw in
                guard let spsBase = spsRaw.baseAddress?.assumingMemoryBound(to: UInt8.self),
                      let ppsBase = ppsRaw.baseAddress?.assumingMemoryBound(to: UInt8.self) else {
                    return
                }
                let ptrs: [UnsafePointer<UInt8>] = [spsBase, ppsBase]
                let sizes: [Int] = [sps.count, pps.count]
                CMVideoFormatDescriptionCreateFromH264ParameterSets(
                    allocator: kCFAllocatorDefault,
                    parameterSetCount: 2,
                    parameterSetPointers: ptrs,
                    parameterSetSizes: sizes,
                    nalUnitHeaderLength: 4,
                    formatDescriptionOut: &formatDesc
                )
            }
        }

        guard let desc = formatDesc else { return }

        let attrs: [CFString: Any] = [
            kCVPixelBufferPixelFormatTypeKey: kCVPixelFormatType_32BGRA,
            kCVPixelBufferMetalCompatibilityKey: true
        ]

        var callback = VTDecompressionOutputCallbackRecord(
            decompressionOutputCallback: { refCon, _, status, _, imageBuffer, _, _ in
                guard status == noErr, let pixelBuffer = imageBuffer, let refCon = refCon else { return }
                let decoder = Unmanaged<HardwareDecoder>.fromOpaque(refCon).takeUnretainedValue()
                decoder.onDecodedBuffer?(pixelBuffer)
            },
            decompressionOutputRefCon: Unmanaged.passUnretained(self).toOpaque()
        )

        VTDecompressionSessionCreate(
            allocator: kCFAllocatorDefault,
            formatDescription: desc,
            decoderSpecification: nil,
            imageBufferAttributes: attrs as CFDictionary,
            outputCallback: &callback,
            decompressionSessionOut: &session
        )
    }

    private func decodeAVCC(payload: Data, session: VTDecompressionSession, formatDesc: CMVideoFormatDescription) {
        var blockBuffer: CMBlockBuffer?
        let count = payload.count

        let status = CMBlockBufferCreateWithMemoryBlock(
            allocator: kCFAllocatorDefault,
            memoryBlock: nil,
            blockLength: count,
            blockAllocator: kCFAllocatorDefault,
            customBlockSource: nil,
            offsetToData: 0,
            dataLength: count,
            flags: 0,
            blockBufferOut: &blockBuffer
        )
        guard status == kCMBlockBufferNoErr, let block = blockBuffer else { return }

        payload.withUnsafeBytes { raw in
            if let base = raw.baseAddress {
                CMBlockBufferReplaceDataBytes(
                    with: base,
                    blockBuffer: block,
                    offsetIntoDestination: 0,
                    dataLength: count
                )
            }
        }

        var sampleBuffer: CMSampleBuffer?
        var sampleSize = count
        let sbStatus = CMSampleBufferCreateReady(
            allocator: kCFAllocatorDefault,
            dataBuffer: block,
            formatDescription: formatDesc,
            sampleCount: 1,
            sampleTimingEntryCount: 0,
            sampleTimingArray: nil,
            sampleSizeEntryCount: 1,
            sampleSizeArray: &sampleSize,
            sampleBufferOut: &sampleBuffer
        )

        if sbStatus == noErr, let sample = sampleBuffer {
            VTDecompressionSessionDecodeFrame(
                session,
                sampleBuffer: sample,
                flags: [._1xRealTimePlayback],
                frameRefcon: nil,
                infoFlagsOut: nil
            )
        }
    }

    private func splitAnnexBNalus(_ data: Data) -> [Data] {
        var result: [Data] = []
        let bytes = [UInt8](data)
        if bytes.count < 4 { return result }

        var start = -1
        var i = 0
        while i < bytes.count - 3 {
            let is4 = (bytes[i] == 0 && bytes[i + 1] == 0 && bytes[i + 2] == 0 && bytes[i + 3] == 1)
            let is3 = (!is4 && bytes[i] == 0 && bytes[i + 1] == 0 && bytes[i + 2] == 1)
            if is4 || is3 {
                if start >= 0 {
                    result.append(Data(bytes[start..<i]))
                }
                i += is4 ? 4 : 3
                start = i
            } else {
                i += 1
            }
        }
        if start >= 0 && start < bytes.count {
            result.append(Data(bytes[start..<bytes.count]))
        }
        return result
    }
}
