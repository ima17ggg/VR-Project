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
    @Binding var pcIP: String
    @Binding var errorMessage: String?
    var onConnect: () -> Void

    var body: some View {
        VStack(spacing: 18) {
            Text("SteamVR iOS Streamer")
                .font(.title2)
                .bold()

            Text("Ingresa la IP local de tu PC con SteamVR abierto (puerto UDP 9944)")
                .font(.footnote)
                .foregroundColor(.secondary)
                .multilineTextAlignment(.center)

            TextField("Ej. 192.168.1.100", text: $pcIP)
                .textFieldStyle(.roundedBorder)
                .keyboardType(.numbersAndPunctuation)
                .autocorrectionDisabled(true)
                .textInputAutocapitalization(.never)
                .frame(maxWidth: 320)

            if let err = errorMessage {
                Text(err)
                    .font(.caption)
                    .foregroundColor(.red)
            }

            Button("Conectar y Entrar en VR") {
                onConnect()
            }
            .buttonStyle(.borderedProminent)
        }
        .padding()
    }
}
