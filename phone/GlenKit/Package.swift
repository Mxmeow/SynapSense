// swift-tools-version:5.9
// GlenKit: the SynapSense BLE protocol (REQUIREMENTS.md section 6) and the alert-to-notification
// logic, with no iOS dependency so `swift test` runs it on the Mac.
import PackageDescription

let package = Package(
    name: "GlenKit",
    platforms: [.iOS(.v17), .macOS(.v14)],
    products: [.library(name: "GlenKit", targets: ["GlenKit"])],
    targets: [
        .target(name: "GlenKit"),
        .testTarget(name: "GlenKitTests", dependencies: ["GlenKit"]),
    ]
)
