// The phone side of the SynapSense BLE link (REQUIREMENTS.md section 6), done once instead of by
// hand in nRF Connect: find the board by its service UUID, connect, subscribe to ALERT and STATUS,
// read their stored values (B7), and stay connected. iOS keeps a pending connect() alive forever,
// also in the background (UIBackgroundModes bluetooth-central), so a dropped link comes back on
// its own as soon as the board is in range again.
import CoreBluetooth
import Foundation
import GlenKit

final class BLEManager: NSObject, ObservableObject {
    static let shared = BLEManager()

    enum Link: Equatable {
        case starting, bluetoothOff, unauthorized, unsupported, searching, connecting, connected
    }

    @Published private(set) var link: Link = .starting
    @Published private(set) var deviceName: String?
    @Published private(set) var status: Status?
    @Published private(set) var lastStatusAt: Date?
    @Published private(set) var history: [HistoryEntry] = []
    /// An EVT arrived and nobody has sent ACK since: the board's alarm light is (or was) latched on.
    @Published private(set) var needsAck = false
    /// Outcome of the last CONTROL write, e.g. "ACK sent".
    @Published private(set) var lastWrite: String?

    static let maxHistory = 300

    private let serviceUUID = CBUUID(string: GlenUUID.service)
    private let alertUUID = CBUUID(string: GlenUUID.alert)
    private let statusUUID = CBUUID(string: GlenUUID.status)
    private let controlUUID = CBUUID(string: GlenUUID.control)

    private var central: CBCentralManager!
    private var peripheral: CBPeripheral?
    private var control: CBCharacteristic?
    private var pendingCommands: [CBCharacteristic: [Command]] = [:]
    private var alertReadPending = false
    private var tracker: AlertTracker

    private let defaults = UserDefaults.standard
    private enum Key {
        static let peripheral = "synapsense.peripheral"
        static let tracker = "synapsense.tracker"
        static let history = "synapsense.history"
        static let needsAck = "synapsense.needsAck"
    }

    private override init() {
        tracker = Self.load(AlertTracker.self, Key.tracker) ?? AlertTracker()
        history = Self.load([HistoryEntry].self, Key.history) ?? []
        needsAck = defaults.bool(forKey: Key.needsAck)
        super.init()
        var options: [String: Any] = [CBCentralManagerOptionShowPowerAlertKey: true]
        #if os(iOS)
        // Lets iOS relaunch the app in the background for BLE events after it was suspended.
        options[CBCentralManagerOptionRestoreIdentifierKey] = "synapsense.central"
        #endif
        central = CBCentralManager(delegate: self, queue: nil, options: options)
    }

    // MARK: Actions from the UI and from notification buttons

    @discardableResult
    func send(_ command: Command) -> Bool {
        guard let p = peripheral, p.state == .connected, let c = control else {
            lastWrite = "\(command.rawValue) not sent: board not connected"
            return false
        }
        pendingCommands[c, default: []].append(command)
        p.writeValue(Data(command.rawValue.utf8), for: c, type: .withResponse)
        lastWrite = "Sending \(command.rawValue)..."
        if command == .ack {
            needsAck = false
            defaults.set(false, forKey: Key.needsAck)
            Notifier.shared.clearDelivered()
        }
        return true
    }

    func clearHistory() {
        history = []
        save(history, Key.history)
        Notifier.shared.clearDelivered()
    }

    /// Drops the remembered board and searches again, e.g. to pair with a different board.
    func forgetDevice() {
        defaults.removeObject(forKey: Key.peripheral)
        if let p = peripheral { central.cancelPeripheralConnection(p) }
        peripheral = nil
        control = nil
        status = nil
        lastStatusAt = nil
        deviceName = nil
        startSearch()
    }

    // MARK: Connection

    private func startSearch() {
        guard central.state == .poweredOn else { return }
        if let s = defaults.string(forKey: Key.peripheral), let id = UUID(uuidString: s),
           let known = central.retrievePeripherals(withIdentifiers: [id]).first {
            connect(known)
            return
        }
        if let already = central.retrieveConnectedPeripherals(withServices: [serviceUUID]).first {
            connect(already)
            return
        }
        link = .searching
        central.scanForPeripherals(withServices: [serviceUUID], options: nil)
    }

    private func connect(_ p: CBPeripheral) {
        peripheral = p
        p.delegate = self
        if let name = p.name { deviceName = name }
        link = .connecting
        central.connect(p, options: nil)
    }

    // MARK: Incoming values

    private func handle(_ alert: Alert, fromRead: Bool) {
        guard let notice = tracker.handle(alert, fromRead: fromRead) else { return }
        save(tracker, Key.tracker)
        if notice.kind.latchesAlarm {
            needsAck = true
            defaults.set(true, forKey: Key.needsAck)
        }
        history.insert(HistoryEntry(date: Date(), notice: notice), at: 0)
        if history.count > Self.maxHistory { history.removeLast(history.count - Self.maxHistory) }
        save(history, Key.history)
        Notifier.shared.post(notice)
    }

    // MARK: Persistence

    private static func load<T: Decodable>(_ type: T.Type, _ key: String) -> T? {
        guard let data = UserDefaults.standard.data(forKey: key) else { return nil }
        return try? JSONDecoder().decode(type, from: data)
    }

    private func save<T: Encodable>(_ value: T, _ key: String) {
        if let data = try? JSONEncoder().encode(value) { defaults.set(data, forKey: key) }
    }
}

extension BLEManager: CBCentralManagerDelegate {
    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        switch central.state {
        case .poweredOn:
            if let p = peripheral, p.state == .connected {
                link = .connected
                p.discoverServices([serviceUUID])
            } else if let p = peripheral {
                connect(p)
            } else {
                startSearch()
            }
        case .poweredOff: link = .bluetoothOff
        case .unauthorized: link = .unauthorized
        case .unsupported: link = .unsupported
        default: link = .starting
        }
    }

    #if os(iOS)
    func centralManager(_ central: CBCentralManager, willRestoreState dict: [String: Any]) {
        if let p = (dict[CBCentralManagerRestoredStatePeripheralsKey] as? [CBPeripheral])?.first {
            peripheral = p
            p.delegate = self
            if let name = p.name { deviceName = name }
        }
    }
    #endif

    func centralManager(_ central: CBCentralManager, didDiscover peripheral: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        central.stopScan()
        defaults.set(peripheral.identifier.uuidString, forKey: Key.peripheral)
        connect(peripheral)
    }

    func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        link = .connected
        if let name = peripheral.name { deviceName = name }
        Notifier.shared.connectionRestored()
        peripheral.discoverServices([serviceUUID])
    }

    func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
        connect(peripheral)
    }

    func centralManager(_ central: CBCentralManager, didDisconnectPeripheral peripheral: CBPeripheral,
                        error: Error?) {
        control = nil
        pendingCommands = [:]
        guard peripheral == self.peripheral else { return }  // forgetDevice() cancelled it
        Notifier.shared.connectionLost(deviceName)
        connect(peripheral)
    }
}

extension BLEManager: CBPeripheralDelegate {
    func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        for s in peripheral.services ?? [] where s.uuid == serviceUUID {
            peripheral.discoverCharacteristics([alertUUID, statusUUID, controlUUID], for: s)
        }
    }

    func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        let chars = service.characteristics ?? []
        control = chars.first { $0.uuid == controlUUID }
        // STATUS before ALERT: the tracker needs the current uptime to spot a board reboot.
        if let st = chars.first(where: { $0.uuid == statusUUID }) {
            peripheral.setNotifyValue(true, for: st)
            peripheral.readValue(for: st)
        }
        if let al = chars.first(where: { $0.uuid == alertUUID }) {
            peripheral.setNotifyValue(true, for: al)
            alertReadPending = true
            peripheral.readValue(for: al)
        }
    }

    func peripheral(_ peripheral: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
        guard error == nil, let data = characteristic.value,
              let text = String(data: data, encoding: .utf8) else { return }
        if characteristic.uuid == statusUUID, let s = Status(payload: text) {
            status = s
            lastStatusAt = Date()
            tracker.noteUptime(s.uptimeSeconds)
            save(tracker, Key.tracker)
        } else if characteristic.uuid == alertUUID, let a = Alert(payload: text) {
            let fromRead = alertReadPending
            alertReadPending = false
            handle(a, fromRead: fromRead)
        }
    }

    func peripheral(_ peripheral: CBPeripheral, didWriteValueFor characteristic: CBCharacteristic, error: Error?) {
        guard var queue = pendingCommands[characteristic], !queue.isEmpty else { return }
        let command = queue.removeFirst()
        pendingCommands[characteristic] = queue
        lastWrite = error == nil ? "\(command.rawValue) sent" : "\(command.rawValue) failed: \(error!.localizedDescription)"
    }
}
