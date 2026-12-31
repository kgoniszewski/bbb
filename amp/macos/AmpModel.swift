import AVFoundation
import Combine
import Foundation

final class AmpModel: ObservableObject {
    let bridge = AmpEngineBridge()
    private let audio = AmpAudioEngine()

    @Published var input: Float = 0
    @Published var gain: Float = 0.72
    @Published var bass: Float = 0.55
    @Published var mid: Float = 0.35
    @Published var treble: Float = 0.62
    @Published var resonance: Float = 0.45
    @Published var presence: Float = 0.55
    @Published var master: Float = 0.45
    @Published var gate: Float = 0.18
    @Published var leadChannel = true
    @Published var cabOn = true
    @Published var irLowCut: Float = 70
    @Published var irHighCut: Float = 6500
    @Published var irName = "Tight 4x12"
    @Published var presetName = "Lead Tight"
    @Published var demoPlaying = false
    @Published var liveInput = false
    @Published var status = "Starting audio…"
    @Published var inPeak: Float = 0
    @Published var outPeak: Float = 0
    @Published var sampleRate: Double = 48000

    private var meterTimer: Timer?

    init() {
        pushAll()
        audio.model = self
        do {
            try audio.start()
            sampleRate = audio.sampleRate
            status = String(format: "Audio running  ·  %.0f Hz", sampleRate)
        } catch {
            status = "Audio failed: \(error.localizedDescription)"
        }
        meterTimer = Timer.scheduledTimer(withTimeInterval: 1.0 / 20.0, repeats: true) { [weak self] _ in
            guard let self else { return }
            self.inPeak = self.bridge.inputPeak()
            self.outPeak = self.bridge.outputPeak()
            self.demoPlaying = self.bridge.demoPlaying()
        }
    }

    func pushAll() {
        bridge.setParam(Int32(0), value: input)
        bridge.setParam(Int32(1), value: gain)
        bridge.setParam(Int32(2), value: bass)
        bridge.setParam(Int32(3), value: mid)
        bridge.setParam(Int32(4), value: treble)
        bridge.setParam(Int32(5), value: resonance)
        bridge.setParam(Int32(6), value: presence)
        bridge.setParam(Int32(7), value: master)
        bridge.setParam(Int32(8), value: gate)
        bridge.setParam(Int32(9), value: leadChannel ? 1 : 0)
        bridge.setParam(Int32(10), value: cabOn ? 1 : 0)
        bridge.setParam(Int32(11), value: irLowCut)
        bridge.setParam(Int32(12), value: irHighCut)
    }

    func set(_ param: Int32, _ value: Float) {
        bridge.setParam(param, value: value)
    }

    func toggleDemo() {
        if bridge.demoPlaying() {
            bridge.stopDemo()
        } else {
            bridge.startDemo()
        }
        demoPlaying = bridge.demoPlaying()
    }

    func loadFactory(_ id: Int32) {
        if bridge.loadFactoryIR(id) {
            irName = bridge.irName()
        }
    }

    func loadIR(url: URL) {
        let accessed = url.startAccessingSecurityScopedResource()
        defer { if accessed { url.stopAccessingSecurityScopedResource() } }
        if bridge.loadIRWav(url.path) {
            irName = bridge.irName()
            cabOn = true
            set(Int32(10), 1)
        } else {
            status = "Could not load IR: \(url.lastPathComponent)"
        }
    }

    func applyPreset(_ name: String) {
        presetName = name
        switch name {
        case "Lead Scooped":
            leadChannel = true; gain = 0.82; bass = 0.62; mid = 0.22; treble = 0.70
            resonance = 0.55; presence = 0.62; master = 0.42
        case "Rhythm Crunch":
            leadChannel = false; gain = 0.48; bass = 0.50; mid = 0.55; treble = 0.50
            resonance = 0.40; presence = 0.45; master = 0.50
        default:
            presetName = "Lead Tight"
            leadChannel = true; gain = 0.72; bass = 0.55; mid = 0.35; treble = 0.62
            resonance = 0.45; presence = 0.55; master = 0.45
        }
        pushAll()
    }
}

final class AmpAudioEngine {
    weak var model: AmpModel?
    private let engine = AVAudioEngine()
    private var source: AVAudioSourceNode?
    private(set) var sampleRate: Double = 48000
    private var inputScratch = [Float](repeating: 0, count: 4096)
    private var diScratch = [Float](repeating: 0, count: 4096)

    func start() throws {
        let hw = engine.outputNode.outputFormat(forBus: 0)
        sampleRate = hw.sampleRate > 0 ? hw.sampleRate : 48000
        model?.bridge.prepare(withSampleRate: sampleRate, maxFrames: 4096)

        let format = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 2)!
        let node = AVAudioSourceNode { [weak self] _, _, frameCount, audioBufferList -> OSStatus in
            guard let self, let model = self.model else { return noErr }
            let abl = UnsafeMutableAudioBufferListPointer(audioBufferList)
            let frames = Int(frameCount)
            guard let left = abl[0].mData?.assumingMemoryBound(to: Float.self) else { return noErr }
            let right = abl.count > 1 ? abl[1].mData?.assumingMemoryBound(to: Float.self) : left

            let n = min(frames, self.diScratch.count)
            if model.liveInput {
                for i in 0..<n { self.diScratch[i] = i < self.inputScratch.count ? self.inputScratch[i] : 0 }
            } else if model.bridge.demoPlaying() {
                for i in 0..<n { self.diScratch[i] = model.bridge.nextDemoSample() }
            } else {
                for i in 0..<n { self.diScratch[i] = 0 }
            }

            self.diScratch.withUnsafeBufferPointer { inBuf in
                guard let src = inBuf.baseAddress, let dstR = right else { return }
                model.bridge.processInput(src, left: left, right: dstR, frames: Int32(n))
            }
            return noErr
        }
        source = node
        engine.attach(node)
        engine.connect(node, to: engine.mainMixerNode, format: format)

        if engine.inputNode.inputFormat(forBus: 0).channelCount > 0 {
            engine.inputNode.installTap(onBus: 0, bufferSize: 1024, format: engine.inputNode.inputFormat(forBus: 0)) { [weak self] buffer, _ in
                guard let self, let ch = buffer.floatChannelData else { return }
                let n = min(Int(buffer.frameLength), self.inputScratch.count)
                let channels = Int(buffer.format.channelCount)
                for i in 0..<n {
                    var s = ch[0][i]
                    if channels > 1 { s = 0.5 * (s + ch[1][i]) }
                    self.inputScratch[i] = s
                }
            }
        }

        try engine.start()
    }
}
