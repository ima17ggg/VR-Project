import ARKit
import simd

final class ARHeadTracker: NSObject, ARSessionDelegate {
    private let session = ARSession()
    // Ajusta el eje de cámara cuando el iPhone va horizontal (Landscape Right) dentro del visor VR
    private let landscapeRollCorrection = simd_quatf(angle: -.pi / 2, axis: SIMD3<Float>(0, 0, 1))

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
        let pos = SIMD3<Float>(t.columns.3.x, t.columns.3.y + 1.6, t.columns.3.z)
        let q = simd_quatf(t) * landscapeRollCorrection

        ios_client_send_pose(
            Double(pos.x),
            Double(pos.y),
            Double(pos.z),
            Double(q.real),
            Double(q.imag.x),
            Double(q.imag.y),
            Double(q.imag.z)
        )
    }
}
