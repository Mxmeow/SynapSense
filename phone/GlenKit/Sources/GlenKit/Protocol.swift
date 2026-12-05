// The SynapSense GATT contract, REQUIREMENTS.md 6.1. Payloads are UTF-8 text, 20 bytes or less.
import Foundation

public enum GlenUUID {
    public static let service = "D96E0001-3B84-4843-8030-0CFB9656EB19"
    public static let alert = "D96E0002-3B84-4843-8030-0CFB9656EB19"
    public static let status = "D96E0003-3B84-4843-8030-0CFB9656EB19"
    public static let control = "D96E0004-3B84-4843-8030-0CFB9656EB19"
}

/// CONTROL writes.
public enum Command: String, Sendable {
    case test = "TEST"
    case ack = "ACK"
    case cancel = "CANCEL"
}

public enum AlertKind: String, Codable, Sendable {
    case none = "NONE"  // nothing since boot
    case pre = "PRE"    // pre-alert started
    case evt = "EVT"    // event confirmed (also sent again, same id, when jerking resumes)
    case clr = "CLR"    // event over
    case can = "CAN"    // pre-alert cancelled (conf 0: by the user)
    case tst = "TST"    // test alert
    case flt = "FLT"    // sensor fault
}

/// ALERT: `TYPE,id,conf,t_s`, e.g. `EVT,3,87,1234`. `t_s` is board uptime in seconds.
public struct Alert: Equatable, Sendable {
    public let kind: AlertKind
    public let id: Int
    public let confidence: Int
    public let deviceSeconds: Int

    public init(kind: AlertKind, id: Int, confidence: Int, deviceSeconds: Int) {
        self.kind = kind
        self.id = id
        self.confidence = confidence
        self.deviceSeconds = deviceSeconds
    }

    public init?(payload: String) {
        let f = Self.fields(payload)
        guard f.count == 4, let kind = AlertKind(rawValue: f[0]),
              let id = Int(f[1]), let conf = Int(f[2]), let t = Int(f[3]) else { return nil }
        self.init(kind: kind, id: id, confidence: conf, deviceSeconds: t)
    }

    static func fields(_ payload: String) -> [String] {
        payload.trimmingCharacters(in: .whitespacesAndNewlines.union(.controlCharacters))
            .split(separator: ",", omittingEmptySubsequences: false).map(String.init)
    }
}

public enum DeviceState: Int, Codable, Sendable {
    case monitoring = 0
    case preAlert = 1
    case alarm = 2
    case cooldown = 3
    case fault = 4
}

/// STATUS: `ST,state,batt,up_s`, e.g. `ST,0,87,1234`; `batt` is `-` when no cell is detected.
public struct Status: Equatable, Sendable {
    public let state: DeviceState
    public let batteryPercent: Int?
    public let uptimeSeconds: Int

    public init(state: DeviceState, batteryPercent: Int?, uptimeSeconds: Int) {
        self.state = state
        self.batteryPercent = batteryPercent
        self.uptimeSeconds = uptimeSeconds
    }

    public init?(payload: String) {
        let f = Alert.fields(payload)
        guard f.count == 4, f[0] == "ST", let s = Int(f[1]), let state = DeviceState(rawValue: s),
              let up = Int(f[3]) else { return nil }
        let batt: Int?
        if f[2] == "-" {
            batt = nil
        } else if let b = Int(f[2]), (0...100).contains(b) {
            batt = b
        } else {
            return nil
        }
        self.init(state: state, batteryPercent: batt, uptimeSeconds: up)
    }
}
