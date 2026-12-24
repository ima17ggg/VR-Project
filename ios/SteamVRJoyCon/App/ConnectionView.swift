import SwiftUI
import MetalKit

struct DiscoveredPC: Identifiable, Equatable {
    let name: String
    let ip: String
    var id: String { ip }
}

enum DiscoveryState: Equatable {
    case searching
    case found([DiscoveredPC])
    case notFound
}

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
    let state: DiscoveryState
    let errorMessage: String?
    var onSelectPC: (DiscoveredPC) -> Void
    var onRetrySearch: () -> Void

    var body: some View {
        VStack(spacing: 22) {
            Text("SteamVR")
                .font(.title2)
                .bold()

            switch state {
            case .searching:
                VStack(spacing: 14) {
                    ProgressView()
                        .controlSize(.large)
                    Text("Buscando PCs con SteamVR abierto...")
                        .font(.headline)
                        .foregroundColor(.secondary)
                }
                .padding(.vertical, 12)

            case .found(let pcs):
                Text("Selecciona tu PC para entrar al visor:")
                    .font(.subheadline)
                    .foregroundColor(.secondary)

                VStack(spacing: 12) {
                    ForEach(pcs) { pc in
                        Button(action: { onSelectPC(pc) }) {
                            HStack(spacing: 12) {
                                Image(systemName: "desktopcomputer")
                                    .font(.title3)
                                Text(pc.name)
                                    .font(.headline)
                            }
                            .frame(minWidth: 240)
                            .padding(.vertical, 10)
                            .padding(.horizontal, 20)
                        }
                        .buttonStyle(.borderedProminent)
                        .controlSize(.large)
                    }
                }

                Button(action: onRetrySearch) {
                    HStack(spacing: 6) {
                        Image(systemName: "arrow.clockwise")
                        Text("Buscar de nuevo")
                    }
                    .font(.footnote)
                }
                .buttonStyle(.plain)
                .foregroundColor(.secondary)
                .padding(.top, 4)

            case .notFound:
                VStack(spacing: 10) {
                    Image(systemName: "wifi.exclamationmark")
                        .font(.system(size: 34))
                        .foregroundColor(.secondary)
                    Text("No encontrado")
                        .font(.headline)
                    Text("Asegúrate de tener SteamVR abierto en tu PC en la misma red Wi-Fi.")
                        .font(.footnote)
                        .foregroundColor(.secondary)
                        .multilineTextAlignment(.center)
                        .frame(maxWidth: 340)
                }

                Button(action: onRetrySearch) {
                    HStack(spacing: 8) {
                        Image(systemName: "arrow.clockwise")
                        Text("Volver a buscar")
                            .font(.headline)
                    }
                    .padding(.horizontal, 20)
                    .padding(.vertical, 8)
                }
                .buttonStyle(.borderedProminent)
            }

            if let err = errorMessage {
                Text(err)
                    .font(.caption)
                    .foregroundColor(.red)
                    .multilineTextAlignment(.center)
            }
        }
        .padding()
    }
}
