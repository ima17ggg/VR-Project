import SwiftUI
import MetalKit

struct MetalVRView: UIViewRepresentable {
    func makeCoordinator() -> Holder {
        Holder()
    }

    final class Holder {
        var renderer: StereoMetalRenderer?
    }

    func makeUIView(context: Context) -> MTKView {
        let view = MTKView()
        let renderer = StereoMetalRenderer(mtkView: view)
        view.delegate = renderer
        context.coordinator.renderer = renderer
        HardwareDecoder.shared.onDecodedBuffer = { pixelBuffer in
            renderer?.updateFrame(pixelBuffer)
        }
        return view
    }

    func updateUIView(_ uiView: MTKView, context: Context) {}
}

struct ConnectionView: View {
    let discoveredIP: String?
    let isSearching: Bool
    @Binding var manualIP: String
    @Binding var errorMessage: String?
    var onOneTapConnect: () -> Void
    var onManualConnect: () -> Void

    @State private var showManualEntry = false

    var body: some View {
        VStack(spacing: 20) {
            Text("SteamVR iOS Streamer")
                .font(.title2)
                .bold()

            // Estado en vivo del auto-descubrimiento en la red Wi-Fi
            if let ip = discoveredIP {
                HStack(spacing: 8) {
                    Circle()
                        .fill(Color.green)
                        .frame(width: 10, height: 10)
                    Text("PC con SteamVR encontrada (\(ip))")
                        .font(.subheadline)
                        .foregroundColor(.green)
                }
                .padding(.horizontal, 14)
                .padding(.vertical, 8)
                .background(Color.green.opacity(0.12))
                .cornerRadius(20)
            } else if isSearching {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Buscando PC con SteamVR en tu Wi-Fi...")
                        .font(.subheadline)
                        .foregroundColor(.secondary)
                }
            } else {
                Text("Abre SteamVR en tu PC (conectada al mismo Wi-Fi)")
                    .font(.footnote)
                    .foregroundColor(.secondary)
            }

            if let err = errorMessage {
                Text(err)
                    .font(.caption)
                    .foregroundColor(.red)
                    .multilineTextAlignment(.center)
            }

            // Botón único principal: si ya detectó la PC entra directo; si no, la busca y conecta automáticamente
            Button(action: onOneTapConnect) {
                HStack(spacing: 10) {
                    Image(systemName: "play.fill")
                    Text(discoveredIP != nil ? "Conectar y Entrar en VR" : "Buscar PC y Conectar")
                        .font(.headline)
                }
                .padding(.horizontal, 24)
                .padding(.vertical, 10)
            }
            .buttonStyle(.borderedProminent)
            .controlSize(.large)
            .disabled(isSearching && discoveredIP == nil)

            // Opción manual plegada por si alguna vez se usa red distinta / cable USB
            Button(showManualEntry ? "Ocultar IP manual" : "Ingresar IP manualmente") {
                showManualEntry.toggle()
            }
            .font(.caption)
            .foregroundColor(.secondary)

            if showManualEntry {
                HStack(spacing: 10) {
                    TextField("Ej. 192.168.100.11", text: $manualIP)
                        .textFieldStyle(.roundedBorder)
                        .keyboardType(.numbersAndPunctuation)
                        .autocorrectionDisabled(true)
                        .textInputAutocapitalization(.never)
                        .frame(maxWidth: 200)

                    Button("Conectar IP") {
                        onManualConnect()
                    }
                    .buttonStyle(.bordered)
                }
            }
        }
        .padding()
    }
}
