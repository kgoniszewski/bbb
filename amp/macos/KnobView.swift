import SwiftUI

struct KnobView: View {
    let title: String
    @Binding var value: Float
    var range: ClosedRange<Float> = 0...1
    var format: (Float) -> String = { String(format: "%.1f", $0 * 10) }
    var onChange: (Float) -> Void

    @State private var dragStart: Float?

    var body: some View {
        VStack(spacing: 8) {
            ZStack {
                Circle()
                    .fill(Color(white: 0.12))
                    .overlay(Circle().stroke(Color(white: 0.35), lineWidth: 2))
                    .frame(width: 64, height: 64)
                Capsule()
                    .fill(Color.orange)
                    .frame(width: 3, height: 18)
                    .offset(y: -16)
                    .rotationEffect(.degrees(Double(normalized) * 270 - 135))
            }
            .gesture(DragGesture(minimumDistance: 0)
                .onChanged { drag in
                    if dragStart == nil { dragStart = value }
                    let span = range.upperBound - range.lowerBound
                    let delta = Float(-drag.translation.height) / 140.0 * span
                    let next = min(range.upperBound, max(range.lowerBound, (dragStart ?? value) + delta))
                    value = next
                    onChange(next)
                }
                .onEnded { _ in dragStart = nil }
            )
            Text(title.uppercased())
                .font(.system(size: 10, weight: .bold, design: .rounded))
                .foregroundStyle(Color(white: 0.12))
            Text(format(value))
                .font(.system(size: 11, weight: .semibold, design: .monospaced))
                .foregroundStyle(Color(red: 0.45, green: 0.18, blue: 0.02))
        }
        .frame(width: 78)
    }

    private var normalized: Float {
        (value - range.lowerBound) / (range.upperBound - range.lowerBound)
    }
}
