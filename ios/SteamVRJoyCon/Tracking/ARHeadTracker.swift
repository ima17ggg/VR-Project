import ARKit
import simd

final class ARHeadTracker: NSObject, ARSessionDelegate {
    private let session = ARSession()
    private var lastGoodPos = SIMD3<Float>(0.0, 1.45, 0.0)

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

        // Solo actualiza la posición X/Y/Z cuando la cámara tiene referencias visuales válidas;
        // si el iPhone está dentro del visor VR con la cámara tapada, congela la posición para no salir volando.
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
    }
}
