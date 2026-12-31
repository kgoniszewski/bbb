import SwiftUI

@main
struct LeadStackApp: App {
    @StateObject private var model = AmpModel()

    var body: some Scene {
        WindowGroup {
            ContentView()
                .environmentObject(model)
                .frame(minWidth: 980, minHeight: 520)
        }
        .defaultSize(width: 1000, height: 540)
        .windowStyle(.hiddenTitleBar)
    }
}
