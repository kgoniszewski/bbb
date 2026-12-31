import SwiftUI
import UniformTypeIdentifiers

struct ContentView: View {
    @EnvironmentObject var model: AmpModel
    @State private var showImporter = false

    var body: some View {
        ZStack(alignment: .top) {
            LinearGradient(colors: [Color(white: 0.07), Color(white: 0.02)], startPoint: .top, endPoint: .bottom)
                .ignoresSafeArea()

            VStack(spacing: 0) {
                header
                faceplate
                cabinetBar
                footer
                Spacer(minLength: 0)
            }
            .padding(18)
        }
        .fileImporter(isPresented: $showImporter, allowedContentTypes: [.wav, .audio]) { result in
            if case .success(let url) = result {
                model.loadIR(url: url)
            }
        }
    }

    private var header: some View {
        HStack {
            VStack(alignment: .leading, spacing: 2) {
                Text("LEAD STACK")
                    .font(.system(size: 28, weight: .black, design: .rounded))
                    .foregroundStyle(.white)
                Text("High-gain 120 W lead amp  ·  original model  ·  not affiliated with Peavey")
                    .font(.system(size: 11))
                    .foregroundStyle(Color(white: 0.55))
            }
            Spacer()
            Picker("Preset", selection: Binding(
                get: { model.presetName },
                set: { model.applyPreset($0) }
            )) {
                Text("Lead Tight").tag("Lead Tight")
                Text("Lead Scooped").tag("Lead Scooped")
                Text("Rhythm Crunch").tag("Rhythm Crunch")
            }
            .frame(width: 180)
        }
        .padding(.bottom, 14)
    }

    private var faceplate: some View {
        VStack(spacing: 18) {
            HStack {
                channelSwitch
                Spacer()
                meter(label: "IN", value: model.inPeak)
                meter(label: "OUT", value: model.outPeak)
            }

            HStack(spacing: 6) {
                KnobView(title: "Input", value: $model.input, range: -20...20, format: { String(format: "%+.0f dB", $0) }) {
                    model.set(Int32(0), $0)
                }
                KnobView(title: "Gain", value: $model.gain) { model.set(Int32(1), $0) }
                KnobView(title: "Bass", value: $model.bass) { model.set(Int32(2), $0) }
                KnobView(title: "Mid", value: $model.mid) { model.set(Int32(3), $0) }
                KnobView(title: "Treble", value: $model.treble) { model.set(Int32(4), $0) }
                KnobView(title: "Resonance", value: $model.resonance) { model.set(Int32(5), $0) }
                KnobView(title: "Presence", value: $model.presence) { model.set(Int32(6), $0) }
                KnobView(title: "Master", value: $model.master) { model.set(Int32(7), $0) }
                KnobView(title: "Gate", value: $model.gate) { model.set(Int32(8), $0) }
            }
        }
        .padding(22)
        .background(
            RoundedRectangle(cornerRadius: 10)
                .fill(LinearGradient(colors: [Color(white: 0.78), Color(white: 0.62)], startPoint: .top, endPoint: .bottom))
        )
        .overlay(RoundedRectangle(cornerRadius: 10).stroke(Color.black.opacity(0.5), lineWidth: 2))
    }

    private var channelSwitch: some View {
        HStack(spacing: 0) {
            channelButton("RHYTHM", on: !model.leadChannel) {
                model.leadChannel = false
                model.set(Int32(9), 0)
            }
            channelButton("LEAD", on: model.leadChannel) {
                model.leadChannel = true
                model.set(Int32(9), 1)
            }
        }
        .background(Color.black.opacity(0.35))
        .clipShape(RoundedRectangle(cornerRadius: 6))
    }

    private func channelButton(_ title: String, on: Bool, action: @escaping () -> Void) -> some View {
        Button(action: action) {
            Text(title)
                .font(.system(size: 12, weight: .bold))
                .padding(.horizontal, 16)
                .padding(.vertical, 8)
                .background(on ? Color.orange : Color.clear)
                .foregroundStyle(on ? Color.black : Color.white)
        }
        .buttonStyle(.plain)
    }

    private func meter(label: String, value: Float) -> some View {
        VStack(alignment: .leading, spacing: 4) {
            Text(label).font(.system(size: 9, weight: .bold)).foregroundStyle(.black.opacity(0.75))
            GeometryReader { geo in
                ZStack(alignment: .leading) {
                    Capsule().fill(Color.black.opacity(0.25))
                    Capsule().fill(value > 0.9 ? Color.red : Color.green)
                        .frame(width: geo.size.width * CGFloat(min(1, value)))
                }
            }
            .frame(width: 90, height: 8)
        }
    }

    private var cabinetBar: some View {
        VStack(spacing: 8) {
            HStack(spacing: 16) {
                Toggle("Cabinet IR", isOn: $model.cabOn)
                    .toggleStyle(.switch)
                    .onChange(of: model.cabOn) { _, on in
                        model.set(Int32(10), on ? 1 : 0)
                    }
                Text(model.irName)
                    .font(.system(size: 12, design: .monospaced))
                    .foregroundStyle(.orange)
                Spacer()
                Button("Tight 4x12") { model.loadFactory(0) }
                Button("Vintage 4x12") { model.loadFactory(1) }
                Button("Open 1x12") { model.loadFactory(2) }
                Button("Load IR…") { showImporter = true }
            }

            HStack(spacing: 18) {
                Text("LOW CUT")
                    .font(.system(size: 10, weight: .bold))
                Slider(value: $model.irLowCut, in: 20...400)
                    .onChange(of: model.irLowCut) { _, value in
                        model.set(Int32(11), value)
                    }
                Text(String(format: "%.0f Hz", model.irLowCut))
                    .font(.system(size: 11, design: .monospaced))
                    .frame(width: 58, alignment: .trailing)
                Text("HIGH CUT")
                    .font(.system(size: 10, weight: .bold))
                Slider(value: $model.irHighCut, in: 2000...16000)
                    .onChange(of: model.irHighCut) { _, value in
                        model.set(Int32(12), value)
                    }
                Text(String(format: "%.0f Hz", model.irHighCut))
                    .font(.system(size: 11, design: .monospaced))
                    .frame(width: 68, alignment: .trailing)
            }
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 12)
        .foregroundStyle(.white)
    }

    private var footer: some View {
        HStack {
            Button(model.demoPlaying ? "Stop Demo Riff" : "Play Demo Riff") {
                model.toggleDemo()
            }
            .keyboardShortcut(.space, modifiers: [])
            Toggle("Live Input", isOn: $model.liveInput)
                .toggleStyle(.switch)
            Spacer()
            Text(model.status)
                .font(.system(size: 11, design: .monospaced))
                .foregroundStyle(Color(white: 0.6))
        }
        .foregroundStyle(.white)
        .padding(.top, 8)
    }
}
