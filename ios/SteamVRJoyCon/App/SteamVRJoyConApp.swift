import SwiftUI
import UIKit

@main
struct SteamVRJoyConApp: App {
    @State private var discoveryState: DiscoveryState = .searching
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
                    state: discoveryState,
                    errorMessage: errorMessage,
                    onSelectPC: { pc in startVRSession(ip: pc.ip) },
                    onRetrySearch: { startDiscovery() }
                )
                .onAppear {
                    startDiscovery()
                }
            }
        }
    }

    private func startDiscovery() {
        errorMessage = nil
        discoveryState = .searching

        DispatchQueue.global(qos: .userInitiated).async {
            var cBuf = [CChar](repeating: 0, count: 1024)
            let count = ios_client_discover_pcs(9944, 2000, &cBuf, cBuf.count)

            var foundList: [DiscoveredPC] = []
            if count > 0 {
                let bytes = cBuf.prefix { $0 != 0 }.map { UInt8(bitPattern: $0) }
                let rawText = String(decoding: bytes, as: UTF8.self)
                for line in rawText.split(separator: "\n") {
                    let parts = line.split(separator: "|", maxSplits: 1)
                    if parts.count == 2 {
                        let name = String(parts[0])
                        let ip = String(parts[1])
                        if !ip.isEmpty {
                            foundList.append(DiscoveredPC(name: name, ip: ip))
                        }
                    }
                }
            }

            DispatchQueue.main.async {
                if foundList.isEmpty {
                    discoveryState = .notFound
                } else {
                    discoveryState = .found(foundList)
                }
            }
        }
    }

    private func startVRSession(ip: String) {
        UIApplication.shared.isIdleTimerDisabled = true

        let ok = ip.withCString { cStr in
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
            errorMessage = "No se pudo conectar al visor."
        }
    }
}
