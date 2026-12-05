// Local notifications for every alert, with the board's commands as notification buttons:
// "I'm OK - cancel" on a pre-alert (CANCEL) and "Acknowledge" on a seizure alarm (ACK).
import Foundation
import GlenKit
import UserNotifications

final class Notifier: NSObject, ObservableObject, UNUserNotificationCenterDelegate {
    static let shared = Notifier()

    /// nil until known. false: the user turned notifications off for this app.
    @Published private(set) var allowed: Bool?

    private static let preCategory = "PRE_ALERT"
    private static let alarmCategory = "SEIZURE"
    private static let cancelAction = "CANCEL"
    private static let ackAction = "ACK"
    private static let linkLostId = "link-lost"
    /// A drop shorter than this (reflash, a wall in between) reconnects before anyone is told.
    private static let linkLostDelay: TimeInterval = 20

    private let center = UNUserNotificationCenter.current()

    /// Call once at launch, before any notification response can arrive.
    func setUp() {
        center.delegate = self
        let cancel = UNNotificationAction(identifier: Self.cancelAction, title: "I'm OK - cancel", options: [])
        let ack = UNNotificationAction(identifier: Self.ackAction, title: "Acknowledge", options: [])
        center.setNotificationCategories([
            UNNotificationCategory(identifier: Self.preCategory, actions: [cancel], intentIdentifiers: []),
            UNNotificationCategory(identifier: Self.alarmCategory, actions: [ack], intentIdentifiers: []),
        ])
        center.requestAuthorization(options: [.alert, .sound, .badge]) { [weak self] _, _ in
            self?.refresh()
        }
    }

    func refresh() {
        center.getNotificationSettings { settings in
            let ok = settings.authorizationStatus == .authorized || settings.authorizationStatus == .provisional
            DispatchQueue.main.async { self.allowed = ok }
        }
    }

    func post(_ notice: Notice) {
        let c = UNMutableNotificationContent()
        c.title = notice.title
        c.body = notice.body
        c.sound = .default
        c.threadIdentifier = "event-\(notice.eventId)"
        switch notice.kind {
        case .preAlert: c.categoryIdentifier = Self.preCategory
        case .seizure, .seizureResumed, .cleared: c.categoryIdentifier = Self.alarmCategory
        default: break
        }
        center.add(UNNotificationRequest(identifier: UUID().uuidString, content: c, trigger: nil))
    }

    func connectionLost(_ name: String?) {
        let c = UNMutableNotificationContent()
        c.title = "Lost connection to \(name ?? "the board")"
        c.body = "Seizure alerts will not reach this phone until it reconnects. It reconnects by itself when the board is in range."
        c.sound = .default
        let trigger = UNTimeIntervalNotificationTrigger(timeInterval: Self.linkLostDelay, repeats: false)
        center.add(UNNotificationRequest(identifier: Self.linkLostId, content: c, trigger: trigger))
    }

    func connectionRestored() {
        center.removePendingNotificationRequests(withIdentifiers: [Self.linkLostId])
        center.removeDeliveredNotifications(withIdentifiers: [Self.linkLostId])
    }

    func clearDelivered() {
        center.removeAllDeliveredNotifications()
    }

    // MARK: UNUserNotificationCenterDelegate

    /// Show banners and play sounds even while the app is open.
    func userNotificationCenter(_ center: UNUserNotificationCenter, willPresent notification: UNNotification,
                                withCompletionHandler completionHandler: @escaping (UNNotificationPresentationOptions) -> Void) {
        completionHandler([.banner, .list, .sound])
    }

    func userNotificationCenter(_ center: UNUserNotificationCenter, didReceive response: UNNotificationResponse,
                                withCompletionHandler completionHandler: @escaping () -> Void) {
        DispatchQueue.main.async {
            switch response.actionIdentifier {
            case Self.cancelAction: BLEManager.shared.send(.cancel)
            case Self.ackAction: BLEManager.shared.send(.ack)
            default: break
            }
            completionHandler()
        }
    }
}
