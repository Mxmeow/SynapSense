// Turns ALERT values into user-facing notices, exactly once each.
//
// The same ALERT value reaches the phone more than once: as a notification, and again from the
// read the app does on every (re)connect (B7: a phone that was away still gets the latest alert).
// The tracker is Codable so the app persists it, and a relaunch does not repeat old alerts.
import Foundation

public enum NoticeKind: String, Codable, Sendable {
    case preAlert
    case seizure
    case seizureResumed
    case cleared
    case cancelledByUser
    case cancelledSubsided
    case test
    case fault

    /// Whether the board's alarm LED is latched on until someone sends ACK.
    public var latchesAlarm: Bool { self == .seizure || self == .seizureResumed }
}

public struct Notice: Equatable, Sendable {
    public let kind: NoticeKind
    public let eventId: Int
    public let title: String
    public let body: String
}

public struct AlertTracker: Codable, Equatable, Sendable {
    private var lastKey: String?
    private var confirmedIds: Set<Int> = []
    private var lastUptime: Int = 0

    public init() {}

    /// Board uptime from STATUS. Uptime going backwards means the board rebooted, and its
    /// event ids start again at 1.
    public mutating func noteUptime(_ seconds: Int) {
        if seconds + 5 < lastUptime { confirmedIds = [] }
        lastUptime = seconds
    }

    /// `fromRead`: the value came from the read on connect, not a live notification. If it is new
    /// to us, it happened while the phone was not listening, and the notice says so. A stored value
    /// can be old, so only live alerts advance the uptime (read STATUS before ALERT on connect).
    public mutating func handle(_ alert: Alert, fromRead: Bool) -> Notice? {
        if !fromRead { noteUptime(alert.deviceSeconds) }
        let key = "\(alert.kind.rawValue),\(alert.id),\(alert.confidence),\(alert.deviceSeconds)"
        guard key != lastKey else { return nil }
        lastKey = key

        let id = alert.id
        let conf = alert.confidence
        var notice: Notice
        switch alert.kind {
        case .none:
            return nil
        case .pre:
            notice = Notice(kind: .preAlert, eventId: id, title: "Pre-alert",
                            body: "Rhythmic jerking detected (confidence \(conf)%). It becomes a seizure alarm in a few seconds unless cancelled.")
        case .evt where confirmedIds.contains(id):
            notice = Notice(kind: .seizureResumed, eventId: id, title: "Seizure resumed",
                            body: "Event \(id): jerking started again.")
        case .evt:
            confirmedIds.insert(id)
            notice = Notice(kind: .seizure, eventId: id, title: "SEIZURE DETECTED",
                            body: "Event \(id) confirmed (confidence \(conf)%).")
        case .clr:
            notice = Notice(kind: .cleared, eventId: id, title: "Event \(id) over",
                            body: "Motion stopped. Acknowledge to turn off the alarm light.")
        case .can where conf == 0:
            notice = Notice(kind: .cancelledByUser, eventId: id, title: "Pre-alert cancelled",
                            body: "Cancelled from the phone.")
        case .can:
            notice = Notice(kind: .cancelledSubsided, eventId: id, title: "Pre-alert cancelled",
                            body: "Motion stopped before it became a seizure alarm.")
        case .tst:
            notice = Notice(kind: .test, eventId: id, title: "Test alert",
                            body: "Phone link works (test \(id)).")
        case .flt:
            notice = Notice(kind: .fault, eventId: id, title: "Sensor fault",
                            body: "The motion sensor is not responding. Detection is off.")
        }
        if fromRead {
            notice = Notice(kind: notice.kind, eventId: notice.eventId, title: notice.title,
                            body: notice.body + " (Received after reconnecting.)")
        }
        return notice
    }
}

/// One line of the in-app history.
public struct HistoryEntry: Codable, Equatable, Identifiable, Sendable {
    public let id: UUID
    public let date: Date
    public let kind: NoticeKind
    public let title: String
    public let body: String

    public init(date: Date, notice: Notice) {
        self.id = UUID()
        self.date = date
        self.kind = notice.kind
        self.title = notice.title
        self.body = notice.body
    }
}
