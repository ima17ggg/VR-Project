import MetalKit
import CoreVideo

final class StereoMetalRenderer: NSObject, MTKViewDelegate {
    private let device: MTLDevice
    private let commandQueue: MTLCommandQueue
    private let pipelineState: MTLRenderPipelineState
    private var textureCache: CVMetalTextureCache?
    private let lock = NSLock()
    private var latestPixelBuffer: CVPixelBuffer?

    init?(mtkView: MTKView) {
        guard let dev = MTLCreateSystemDefaultDevice(),
              let queue = dev.makeCommandQueue(),
              let library = dev.makeDefaultLibrary() else {
            return nil
        }

        self.device = dev
        self.commandQueue = queue
        mtkView.device = dev
        mtkView.colorPixelFormat = .bgra8Unorm
        mtkView.preferredFramesPerSecond = 60
        mtkView.clearColor = MTLClearColor(red: 0, green: 0, blue: 0, alpha: 1)

        CVMetalTextureCacheCreate(kCFAllocatorDefault, nil, dev, nil, &textureCache)

        let desc = MTLRenderPipelineDescriptor()
        desc.vertexFunction = library.makeFunction(name: "vrVertexShader")
        desc.fragmentFunction = library.makeFunction(name: "vrFragmentShader")
        desc.colorAttachments[0].pixelFormat = mtkView.colorPixelFormat

        guard let pso = try? dev.makeRenderPipelineState(descriptor: desc) else {
            return nil
        }
        self.pipelineState = pso
        super.init()
    }

    func updateFrame(_ pixelBuffer: CVPixelBuffer) {
        lock.lock()
        latestPixelBuffer = pixelBuffer
        lock.unlock()
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        lock.lock()
        let pb = latestPixelBuffer
        lock.unlock()

        guard let drawable = view.currentDrawable,
              let passDesc = view.currentRenderPassDescriptor,
              let cmdBuf = commandQueue.makeCommandBuffer() else {
            return
        }

        if let pixelBuffer = pb, let cache = textureCache {
            let width = CVPixelBufferGetWidth(pixelBuffer)
            let height = CVPixelBufferGetHeight(pixelBuffer)
            var cvTexOut: CVMetalTexture?

            CVMetalTextureCacheCreateTextureFromImage(
                kCFAllocatorDefault,
                cache,
                pixelBuffer,
                nil,
                .bgra8Unorm,
                width,
                height,
                0,
                &cvTexOut
            )

            if let cvTex = cvTexOut,
               let mtlTex = CVMetalTextureGetTexture(cvTex),
               let enc = cmdBuf.makeRenderCommandEncoder(descriptor: passDesc) {
                enc.setRenderPipelineState(pipelineState)
                enc.setFragmentTexture(mtlTex, index: 0)
                enc.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
                enc.endEncoding()
            }
        } else if let enc = cmdBuf.makeRenderCommandEncoder(descriptor: passDesc) {
            enc.endEncoding()
        }

        cmdBuf.present(drawable)
        cmdBuf.commit()
    }
}
