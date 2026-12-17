import ARKit
import simd

final class ARHeadTracker: NSObject, ARSessionDelegate {
    private let session = ARSession()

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
        // En ARKit, frame.camera.transform ya tiene sus ejes locales orientados en Landscape Right
        // (+X hacia el puerto de carga a la derecha, +Y arriba, -Z mirando al frente), identico a SteamVR.
        let t = frame.camera.transform
        let pos = SIMD3<Float>(t.columns.3.x, t.columns.3.y + 1.6, t.columns.3.z)
        let q = simd_quatf(t)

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
