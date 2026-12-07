// swift test (in phone/GlenKit). Payloads are the real ones seen on the board on 2026-12-05.
import Foundation
import Testing
@testable import GlenKit

@Test func parsesAlerts() {
    #expect(Alert(payload: "EVT,1,92,341") == Alert(kind: .evt, id: 1, confidence: 92, deviceSeconds: 341))
    #expect(Alert(payload: "TST,1,0,538\n")?.kind == .tst)
    #expect(Alert(payload: "CAN,2,0,512\0")?.confidence == 0)
    #expect(Alert(payload: "NONE,0,0,0")?.kind == AlertKind.none)
    #expect(Alert(payload: "XYZ,1,2,3") == nil)
    #expect(Alert(payload: "EVT,1,92") == nil)
    #expect(Alert(payload: "") == nil)
}

@Test func parsesStatus() {
    #expect(Status(payload: "ST,0,90,550") == Status(state: .monitoring, batteryPercent: 90, uptimeSeconds: 550))
    #expect(Status(payload: "ST,3,-,380") == Status(state: .cooldown, batteryPercent: nil, uptimeSeconds: 380))
    #expect(Status(payload: "ST,9,-,1") == nil)
    #expect(Status(payload: "ST,0,101,1") == nil)
    #expect(Status(payload: "XX,0,50,1") == nil)
}

@Test func realSessionProducesOneNoticePerAlert() {
    var t = AlertTracker()
    let seen = ["TST,1,0,320", "PRE,1,94,334", "EVT,1,92,341", "CLR,1,93,365", "PRE,2,90,505", "CAN,2,0,512"]
        .compactMap { t.handle(Alert(payload: $0)!, fromRead: false)?.kind }
    #expect(seen == [.test, .preAlert, .seizure, .cleared, .preAlert, .cancelledByUser])
}

@Test func readAfterNotifyIsNotRepeated() {
    var t = AlertTracker()
    #expect(t.handle(Alert(payload: "EVT,1,92,341")!, fromRead: false) != nil)
    #expect(t.handle(Alert(payload: "EVT,1,92,341")!, fromRead: true) == nil)
}

@Test func alertMissedWhileAwayIsFlagged() {
    var t = AlertTracker()
    let n = t.handle(Alert(payload: "EVT,1,92,341")!, fromRead: true)
    #expect(n?.kind == .seizure)
    #expect(n?.body.contains("after reconnecting") == true)
}

@Test func resumedEpisodeIsNotANewSeizure() {
    var t = AlertTracker()
    #expect(t.handle(Alert(payload: "EVT,1,92,341")!, fromRead: false)?.kind == .seizure)
    #expect(t.handle(Alert(payload: "CLR,1,93,365")!, fromRead: false)?.kind == .cleared)
    #expect(t.handle(Alert(payload: "EVT,1,88,380")!, fromRead: false)?.kind == .seizureResumed)
}

@Test func rebootRestartsEventIds() {
    var t = AlertTracker()
    _ = t.handle(Alert(payload: "EVT,1,92,341")!, fromRead: false)
    t.noteUptime(12)  // board rebooted
    #expect(t.handle(Alert(payload: "EVT,1,90,40")!, fromRead: false)?.kind == .seizure)
}

@Test func oldStoredAlertIsNotMistakenForReboot() {
    var t = AlertTracker()
    _ = t.handle(Alert(payload: "EVT,1,92,341")!, fromRead: false)
    t.noteUptime(1000)
    _ = t.handle(Alert(payload: "CLR,1,93,365")!, fromRead: true)  // stored value, older than uptime
    #expect(t.handle(Alert(payload: "EVT,1,88,1005")!, fromRead: false)?.kind == .seizureResumed)
}

@Test func subsidedCancelDiffersFromUserCancel() {
    var t = AlertTracker()
    #expect(t.handle(Alert(payload: "CAN,1,71,99")!, fromRead: false)?.kind == .cancelledSubsided)
}

@Test func noneIsSilent() {
    var t = AlertTracker()
    #expect(t.handle(Alert(payload: "NONE,0,0,3")!, fromRead: true) == nil)
}

@Test func trackerSurvivesRelaunch() throws {
    var t = AlertTracker()
    _ = t.handle(Alert(payload: "EVT,1,92,341")!, fromRead: false)
    var restored = try JSONDecoder().decode(AlertTracker.self, from: JSONEncoder().encode(t))
    #expect(restored.handle(Alert(payload: "EVT,1,92,341")!, fromRead: true) == nil)
}
