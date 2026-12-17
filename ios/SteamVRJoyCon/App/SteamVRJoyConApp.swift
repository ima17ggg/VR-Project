import SwiftUI
import UIKit

@main
struct SteamVRJoyConApp: App {
    @State private var pcIP: String = "192.168.1.100"
    @State private var connected: Bool = false
    @State private var errorMessage: String?
    private let headTracker = ARHeadTracker()

    var body: some Scene {
        WindowGroup {
            if connected {
                MetalVRView()
                    .ignoresSafeArea()
                    .statusBarHidden(true)
            } else {
                ConnectionView(
                    pcIP: $pcIP,
                    errorMessage: $errorMessage,
                    onConnect: connectToPC
                )
            }
        }
    }

    private func connectToPC() {
        UIApplication.shared.isIdleTimerDisabled = true

        let ok = pcIP.withCString { cStr in
            ios_client_connect(cStr, 9944, { dataPtr, len, _ in
                guard let ptr = dataPtr else { return }
                HardwareDecoder.shared.decodeAnnexBFrame(ptr: ptr, length: len)
            })
        }

        if ok {
            errorMessage = nil
            headTracker.start()
            connected = true
        } else {
            errorMessage = "No se pudo abrir la conexión UDP. Verifica la dirección IP."
        }
    }
}
