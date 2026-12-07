import SwiftUI

@main
struct SynapSenseApp: App {
    @ObservedObject private var ble = BLEManager.shared
    @ObservedObject private var notifier = Notifier.shared

    init() {
        // Both at launch, not on first draw: iOS may relaunch the app in the background (BLE state
        // restoration, or a tap on a notification button) without ever showing the UI.
        Notifier.shared.setUp()
        _ = BLEManager.shared
    }

    var body: some Scene {
        WindowGroup {
            ContentView()
                .environmentObject(ble)
                .environmentObject(notifier)
        }
    }
}
