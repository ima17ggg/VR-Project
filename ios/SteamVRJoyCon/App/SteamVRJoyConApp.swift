import SwiftUI
import UIKit

@main
struct SteamVRJoyConApp: App {
    @AppStorage("lastPcIP") private var manualIP: String = "192.168.100.11"
    @State private var discoveredIP: String?
    @State private var isSearching: Bool = false
    @State private var connected: Bool = false
    @State private var errorMessage: String?
    @State private var autoScanActive: Bool = true

    private let headTracker = ARHeadTracker()

    var body: some Scene {
        WindowGroup {
            if connected {
                MetalVRView()
                    .ignoresSafeArea()
                    .statusBarHidden(true)
            } else {
                ConnectionView(
                    discoveredIP: discoveredIP,
                    isSearching: isSearching,
                    manualIP: $manualIP,
                    errorMessage: $errorMessage,
                    onOneTapConnect: handleOneTapConnect,
                    onManualConnect: { startVRSession(ip: manualIP) }
                )
                .onAppear {
                    autoScanActive = true
                    runAutoDiscoveryLoop()
                }
                .onDisappear {
                    autoScanActive = false
                }
            }
        }
    }

    private static func discoverPCBlocking(timeoutMs: UInt32) -> String? {
        var cBuf = [CChar](repeating: 0, count: 64)
        let ok = ios_client_discover_pc(9944, timeoutMs, &cBuf, cBuf.count)
        guard ok else { return nil }
        let bytes = cBuf.prefix { $0 != 0 }.map { UInt8(bitPattern: $0) }
        let ip = String(decoding: bytes, as: UTF8.self)
        return ip.isEmpty ? nil : ip
    }

    private func runAutoDiscoveryLoop() {
        guard autoScanActive, !connected, discoveredIP == nil, !isSearching else { return }
        isSearching = true

        DispatchQueue.global(qos: .userInitiated).async {
            let foundIP = Self.discoverPCBlocking(timeoutMs: 900)
            DispatchQueue.main.async {
                isSearching = false
                if let ip = foundIP {
                    discoveredIP = ip
                    manualIP = ip
                    errorMessage = nil
                } else if autoScanActive && !connected {
                    // Reintenta automáticamente cada 1.5s hasta que abras SteamVR en tu PC
                    DispatchQueue.main.asyncAfter(deadline: .now() + 1.5) {
                        runAutoDiscoveryLoop()
                    }
                }
            }
        }
    }

    private func handleOneTapConnect() {
        if let ip = discoveredIP {
            startVRSession(ip: ip)
            return
        }

        errorMessage = nil
        isSearching = true
        DispatchQueue.global(qos: .userInitiated).async {
            let foundIP = Self.discoverPCBlocking(timeoutMs: 1200)
            DispatchQueue.main.async {
                isSearching = false
                if let ip = foundIP {
                    discoveredIP = ip
                    manualIP = ip
                    startVRSession(ip: ip)
                } else {
                    errorMessage = "No se detectó SteamVR en la red Wi-Fi. Verifica que SteamVR esté abierto en tu PC."
                    runAutoDiscoveryLoop()
                }
            }
        }
    }

    private func startVRSession(ip: String) {
        autoScanActive = false
        UIApplication.shared.isIdleTimerDisabled = true

        let ok = ip.withCString { cStr in
            ios_client_connect(cStr, 9944, { dataPtr, len, _ in
                guard let ptr = dataPtr else { return }
                HardwareDecoder.shared.decodeAnnexBFrame(ptr: ptr, length: len)
            })
        }

        if ok {
            manualIP = ip
            errorMessage = nil
            headTracker.start()
            connected = true
        } else {
            errorMessage = "No se pudo abrir la conexión UDP con \(ip)."
        }
    }
}
