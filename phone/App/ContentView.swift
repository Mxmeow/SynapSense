// One screen: what the board is doing now, the three commands, and the alert history.
import GlenKit
import SwiftUI
#if canImport(UIKit)
import UIKit
#endif

struct ContentView: View {
    @EnvironmentObject private var ble: BLEManager
    @EnvironmentObject private var notifier: Notifier
    @Environment(\.scenePhase) private var scenePhase
    @State private var confirmClear = false

    var body: some View {
        NavigationStack {
            List {
                if notifier.allowed == false {
                    Section {
                        Label("Notifications are off, so alerts only show while this app is open.",
                              systemImage: "bell.slash.fill")
                            .foregroundStyle(.red)
                        Button("Turn on in Settings", action: openSettings)
                    }
                }
                Section { StatusCard() }
                Section { CommandButtons() } footer: {
                    if let w = ble.lastWrite { Text(w) }
                }
                Section("History") {
                    if ble.history.isEmpty {
                        Text("No alerts yet. Send a test alert to try the link.")
                            .foregroundStyle(.secondary)
                    }
                    ForEach(ble.history) { HistoryRow(entry: $0) }
                }
            }
            .navigationTitle(ble.deviceName ?? "SynapSense")
            .toolbar {
                ToolbarItem {
                    Menu {
                        Button("Clear history", systemImage: "trash", role: .destructive) { confirmClear = true }
                            .disabled(ble.history.isEmpty)
                        Button("Forget this board", systemImage: "arrow.triangle.2.circlepath") { ble.forgetDevice() }
                    } label: {
                        Image(systemName: "ellipsis.circle")
                    }
                }
            }
            .confirmationDialog("Clear all alert history?", isPresented: $confirmClear, titleVisibility: .visible) {
                Button("Clear history", role: .destructive) { ble.clearHistory() }
            }
        }
        .onChange(of: scenePhase) { _, phase in
            if phase == .active { notifier.refresh() }
        }
    }

    private func openSettings() {
        #if canImport(UIKit)
        if let url = URL(string: UIApplication.openSettingsURLString) { UIApplication.shared.open(url) }
        #endif
    }
}

private struct StatusCard: View {
    @EnvironmentObject private var ble: BLEManager
    /// STATUS arrives every 10 s (B6). Silence for longer means the link or the board has a problem.
    private static let staleAfter: TimeInterval = 25

    var body: some View {
        TimelineView(.periodic(from: .now, by: 1)) { context in
            let look = appearance(now: context.date)
            VStack(alignment: .leading, spacing: 10) {
                HStack(spacing: 12) {
                    Image(systemName: look.icon)
                        .font(.system(size: 34, weight: .semibold))
                    VStack(alignment: .leading, spacing: 2) {
                        Text(look.title).font(.title2.bold())
                        Text(look.subtitle).font(.subheadline)
                    }
                }
                if ble.link == .connected, let s = ble.status {
                    HStack {
                        Label(s.batteryPercent.map { "Battery \($0)%" } ?? "No battery (USB power)",
                              systemImage: s.batteryPercent == nil ? "powerplug" : "battery.75")
                        Spacer()
                        if let at = ble.lastStatusAt {
                            Text("Updated \(Int(context.date.timeIntervalSince(at)))s ago")
                        }
                    }
                    .font(.footnote)
                }
            }
            .foregroundStyle(.white)
            .padding()
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(look.color, in: RoundedRectangle(cornerRadius: 14))
        }
        .listRowInsets(EdgeInsets())
    }

    private struct Look {
        let title: String
        let subtitle: String
        let icon: String
        let color: Color
    }

    private func appearance(now: Date) -> Look {
        switch ble.link {
        case .starting: return Look(title: "Starting", subtitle: "Waiting for Bluetooth", icon: "hourglass", color: .gray)
        case .bluetoothOff: return Look(title: "Bluetooth is off", subtitle: "Turn it on in Control Center", icon: "antenna.radiowaves.left.and.right.slash", color: .gray)
        case .unauthorized: return Look(title: "Bluetooth not allowed", subtitle: "Settings > SynapSense > Bluetooth", icon: "hand.raised.fill", color: .gray)
        case .unsupported: return Look(title: "No Bluetooth LE", subtitle: "This device cannot talk to the board", icon: "xmark.octagon.fill", color: .gray)
        case .searching: return Look(title: "Searching", subtitle: "Looking for a SynapSense board nearby", icon: "magnifyingglass", color: .gray)
        case .connecting: return Look(title: "Connecting", subtitle: "Reconnects by itself when the board is in range", icon: "antenna.radiowaves.left.and.right", color: .gray)
        case .connected: break
        }
        guard let s = ble.status, let at = ble.lastStatusAt else {
            return Look(title: "Connected", subtitle: "Waiting for the first status", icon: "checkmark.circle", color: .gray)
        }
        let age = now.timeIntervalSince(at)
        if age > Self.staleAfter {
            return Look(title: "No heartbeat", subtitle: "Nothing from the board for \(Int(age)) s", icon: "exclamationmark.triangle.fill", color: .orange)
        }
        switch s.state {
        case .monitoring: return Look(title: "Monitoring", subtitle: "No seizure activity", icon: "waveform.path.ecg", color: .green)
        case .preAlert: return Look(title: "Pre-alert", subtitle: "Rhythmic jerking detected", icon: "exclamationmark.triangle.fill", color: .orange)
        case .alarm: return Look(title: "SEIZURE ALARM", subtitle: "Seizure in progress", icon: "light.beacon.max.fill", color: .red)
        case .cooldown: return Look(title: "Event over", subtitle: "Watching in case it resumes", icon: "clock.arrow.circlepath", color: .blue)
        case .fault: return Look(title: "Sensor fault", subtitle: "Detection is off", icon: "xmark.octagon.fill", color: .purple)
        }
    }
}

private struct CommandButtons: View {
    @EnvironmentObject private var ble: BLEManager

    var body: some View {
        let connected = ble.link == .connected
        let preAlert = ble.status?.state == .preAlert
        Group {
            Button {
                ble.send(.ack)
            } label: {
                Label(ble.needsAck ? "Acknowledge alarm" : "Acknowledge", systemImage: "checkmark.seal.fill")
                    .fontWeight(ble.needsAck ? .bold : .regular)
            }
            .tint(ble.needsAck ? .red : .accentColor)
            Button {
                ble.send(.cancel)
            } label: {
                Label("Cancel pre-alert (I'm OK)", systemImage: "hand.raised.fill")
                    .fontWeight(preAlert ? .bold : .regular)
            }
            .tint(.orange)
            .disabled(!preAlert)
            Button {
                ble.send(.test)
            } label: {
                Label("Send test alert", systemImage: "bell.badge")
            }
        }
        .disabled(!connected)
    }
}

private struct HistoryRow: View {
    let entry: HistoryEntry

    var body: some View {
        HStack(alignment: .top, spacing: 12) {
            Image(systemName: icon).foregroundStyle(color).frame(width: 24)
            VStack(alignment: .leading, spacing: 2) {
                HStack {
                    Text(entry.title).font(.headline)
                    Spacer()
                    Text(entry.date, format: .dateTime.hour().minute().second())
                        .font(.caption).foregroundStyle(.secondary)
                }
                Text(entry.body).font(.subheadline).foregroundStyle(.secondary)
            }
        }
    }

    private var icon: String {
        switch entry.kind {
        case .preAlert: return "exclamationmark.triangle.fill"
        case .seizure, .seizureResumed: return "light.beacon.max.fill"
        case .cleared: return "checkmark.circle.fill"
        case .cancelledByUser, .cancelledSubsided: return "xmark.circle.fill"
        case .test: return "bell.badge.fill"
        case .fault: return "xmark.octagon.fill"
        }
    }

    private var color: Color {
        switch entry.kind {
        case .preAlert: return .orange
        case .seizure, .seizureResumed, .fault: return .red
        case .cleared: return .blue
        case .cancelledByUser, .cancelledSubsided: return .gray
        case .test: return .green
        }
    }
}
