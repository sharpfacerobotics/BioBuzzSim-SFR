import SwiftUI
import UniformTypeIdentifiers

enum Action: String, Identifiable {
    case read = "Read", write = "Write settings", reset = "Restore defaults", off = "Turn signal off", flash = "Switch mode"
    var id: String { rawValue }
    var detail: String {
        switch self {
        case .read: return "Discard your edits and read the servo again?"
        case .write: return "This will change the connected servo. Save a backup first and keep the mechanism clear. Hardware writes are experimental."
        case .off: return "The servo may release its hold. Support the mechanism and keep it clear."
        case .reset: return "This replaces the connected servo’s configuration with factory defaults. The servo may move."
        case .flash: return "Experimental firmware installation erases the current firmware and can reset settings or leave the servo unusable if interrupted. Save settings first. Keep power and USB connected and the mechanism clear."
        }
    }
}

final class Lifecycle: NSObject, NSApplicationDelegate {
    static var installing = false
    func applicationShouldTerminate(_ sender: NSApplication) -> NSApplication.TerminateReply {
        Self.installing ? .terminateCancel : .terminateNow
    }
    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}

final class Station: ObservableObject {
    @Published var original: Servo?
    @Published var draft: Servo?
    @Published var metrics: Telemetry?
    @Published var status = "Checking USB…"
    @Published var busy = false
    @Published var image: Firmware?
    @Published var progress: Double?
    @Published var confirmation: Action?
    @Published var failure: String?
    @Published var page = 0
    @Published var live = false
    var dirty: Bool { draft != original }
    var editable: Bool { original?.model == "MAXMK2" }
    private let worker = DispatchQueue(label: "local.axon.usb",qos:.userInitiated)
    private var polling = false

    func poll() {
        guard !busy, live, !polling else { return }
        polling = true
        worker.async {
            let value = try? Programmer().telemetry()
            DispatchQueue.main.async {
                self.polling = false
                if !self.busy {
                    self.metrics = value
                    if value == nil { self.live = false; self.status = "Programmer unavailable. Reconnect and click Read." }
                }
            }
        }
    }

    func run(_ action: Action) {
        guard !busy else { return }
        let base = original, edits = draft, file = image
        busy = true
        status = action == .read ? "Reading programmer and servo…" : action.rawValue + "…"
        if action == .flash {
            Lifecycle.installing = true
            progress = 0
            NSApp.windows.first?.standardWindowButton(.closeButton)?.isEnabled = false
        }
        worker.async {
            var result: Servo?, telemetry: Telemetry?, message: String
            var failed = false
            let activity = ProcessInfo.processInfo.beginActivity(options: [.userInitiated, .idleSystemSleepDisabled], reason: "Communicate with MK2")
            defer { ProcessInfo.processInfo.endActivity(activity) }
            do {
                let usb = try Programmer()
                try usb.identify()
                telemetry = try usb.telemetry()
                switch action {
                case .read:
                    result = try usb.readServo()
                    message = "Settings read from servo."
                case .off:
                    try usb.disableSignal()
                    telemetry = try usb.telemetry()
                    result = try? usb.readServo()
                    message = result == nil ? "Signal off. No servo detected. Retry Read." : "Signal off. Settings refreshed."
                case .write:
                    guard let base, let edits else { throw Problem("Read a servo first.") }
                    result = try usb.write(from:base,to:edits)
                    message = "Settings written and verified."
                case .reset:
                    guard let base else { throw Problem("Read a servo first.") }
                    result = try usb.reset(base)
                    message = "Defaults restored and settings reloaded."
                case .flash:
                    guard let base, let file else { throw Problem("Read a servo and choose firmware first.") }
                    try usb.update(file,servo:base) { value in DispatchQueue.main.async { self.progress = value } }
                    result = try usb.readServo()
                    message = "Verified " + file.title + " on MAX MK2."
                }
            } catch {
                failed = true
                message = error.localizedDescription
            }
            DispatchQueue.main.async { [result, telemetry, message, failed] in
                self.metrics = telemetry
                self.original = result
                self.draft = result
                self.status = message
                self.busy = false
                self.progress = nil
                if action == .flash {
                    Lifecycle.installing = false
                    NSApp.windows.first?.standardWindowButton(.closeButton)?.isEnabled = true
                }
                if failed && action != .read { self.failure = message }
            }
        }
    }
    func chooseFirmware(_ name: String? = nil) {
        let url: URL
        if let name {
            url = FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent("Robotics/Axon_MAX_MK2_" + name + "_Mode.sfm")
        } else {
            guard let chosen = openFile("sfm") else { return }
            url = chosen
        }
        image = nil
        do { image = try Firmware(Data(contentsOf:url)) } catch { failure = error.localizedDescription }
    }
    func openFile(_ ext: String) -> URL? {
        let panel = NSOpenPanel()
        panel.directoryURL = FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent("Robotics")
        panel.allowedContentTypes = [UTType(filenameExtension:ext) ?? .data]
        return panel.runModal() == .OK ? panel.url : nil
    }
    func load() {
        guard let base = original, let url = openFile("svp") else { return }
        do {
            draft = try base.importing(Data(contentsOf:url))
            status = "Loaded settings for review. Click Write to apply."
        } catch { failure = error.localizedDescription }
    }
    func save() {
        guard let original else { return }
        let panel = NSSavePanel()
        panel.nameFieldStringValue = "MAXMK2-" + (original.continuous ? "CR" : "Servo") + ".svp"
        panel.allowedContentTypes = [UTType(filenameExtension:"svp") ?? .data]
        if panel.runModal() == .OK, let url = panel.url {
            do {
                try original.svp.write(to:url,options:.atomic)
                status = "Saved the last settings read from the servo."
            } catch { failure = error.localizedDescription }
        }
    }
}

struct Editor: View {
    @Binding var servo: Servo
    func byte(_ index: Int) -> Binding<Int> {
        Binding(get:{ Int(servo.bytes[index]) },set:{ servo.bytes[index] = UInt8($0) })
    }
    func bit(_ index: Int) -> Binding<Bool> {
        Binding(get:{ servo.bytes[index] & 1 != 0 },set:{ servo.bytes[index] = (servo.bytes[index] & 254) | ($0 ? 1 : 0) })
    }
    func number(_ label: String, _ value: Binding<Int>, _ range: ClosedRange<Int>, _ units: String = "") -> some View {
        HStack {
            Text(label)
            Spacer()
            Text("\(value.wrappedValue)" + units).monospacedDigit()
            Stepper(label,value:value,in:range).labelsHidden()
        }
    }
    var body: some View {
        Form {
            Section("Response") {
                if !servo.continuous { TextField("Model name",text:$servo.name).help("Up to 12 ASCII characters") }
                number("Power limit",byte(6),25...255," / 255")
                Toggle("Reverse direction",isOn:bit(20))
                Toggle("Power-on sound",isOn:bit(26))
                if servo.continuous {
                    number("Protection",byte(15),1...250)
                } else {
                    number("Damping",byte(1),1...255)
                    Picker("Sensitivity",selection:byte(2)) {
                        Text("Ultra high").tag(25)
                        Text("High").tag(50)
                        Text("Medium").tag(100)
                        Text("Low").tag(150)
                    }
                    Picker("Soft start",selection:byte(10)) {
                        ForEach(1...10,id:\.self) { Text("Level \($0)").tag($0) }
                        Text("Level 11").tag(255)
                    }
                    Picker("Signal loss",selection:Binding<Int>(get:{Int(servo.bytes[20] & 72)},set:{
                        servo.bytes[20] = (servo.bytes[20] & 183) | UInt8($0)
                    })) {
                        Text("Release").tag(0)
                        Text("Hold position").tag(64)
                        Text("Return to neutral").tag(72)
                    }
                }
            }
            if !servo.continuous {
                Section("Travel") {
                    number("Left limit",byte(9),10...255)
                    number("Neutral offset",$servo.neutral,-25...25)
                    number("Right limit",byte(8),10...255)
                }
                Section("Overload protection") {
                    ForEach(0..<3,id:\.self) { i in
                        let power = byte(12+i), time = byte(15+i)
                        HStack {
                            Text("Stage \(i+1)")
                            Spacer()
                            Text(String(format:"%.1f s",Double(time.wrappedValue)*0.077)).monospacedDigit()
                            Stepper("Time",value:time,in:0...136).labelsHidden()
                            Text(String(format:"%.0f%%",Double(power.wrappedValue)/2.55)).monospacedDigit().frame(width:55)
                            Stepper("Power",value:power,in:26...255).labelsHidden()
                        }
                    }
                }
            }
        }.formStyle(.grouped)
    }
}

struct Dashboard: View {
    @StateObject private var station = Station()
    private let timer = Timer.publish(every:0.75,on:.main,in:.common).autoconnect()
    func metric(_ title: String, _ value: String) -> some View {
        VStack(alignment:.leading,spacing:5) {
            Text(title).font(.caption).foregroundStyle(.secondary)
            Text(value).font(.system(.title3,design:.rounded,weight:.semibold)).monospacedDigit()
        }.frame(maxWidth:.infinity,alignment:.leading)
    }
    var header: some View {
        HStack(spacing:14) {
            Image(systemName:"dial.medium.fill").font(.system(size:36)).foregroundStyle(.teal)
            VStack(alignment:.leading,spacing:4) {
                Text("Axon MK2").font(.title.bold())
                HStack {
                    Circle().fill(station.metrics == nil ? Color.secondary : .green).frame(width:8,height:8)
                    Text(station.metrics == nil ? "Programmer offline" : "Programmer connected")
                    Text("·").foregroundStyle(.tertiary)
                    Text(station.original.map { $0.model + "  ·  " + $0.mode } ?? "Awaiting servo").foregroundStyle(.secondary)
                }
            }
            Spacer()
            if station.busy { ProgressView().controlSize(.small) }
            Button { if station.dirty { station.confirmation = .read } else { station.run(.read) } } label: {
                Label("Read",systemImage:"arrow.clockwise")
            }.buttonStyle(.borderedProminent).controlSize(.large).keyboardShortcut("r")
        }
    }
    var firmware: some View {
        Form {
            Section("MAX MK2 mode") {
                Text("Choose an original firmware file from your Robotics folder. Selecting a file only validates it.")
                HStack {
                    Button("Servo mode") { station.chooseFirmware("Servo") }
                    Button("Continuous rotation") { station.chooseFirmware("CR") }
                    Spacer()
                    Button("Browse…") { station.chooseFirmware() }
                }
                if let img = station.image {
                    Label(img.title + "  ·  " + String(img.records.count) + " verified records",systemImage:"checkmark.seal.fill").foregroundStyle(.teal)
                    Text("SHA-256  " + img.digest).font(.system(.caption,design:.monospaced)).textSelection(.enabled)
                }
            }
            Section("Install firmware") {
                Text("Experimental. Back up the current settings, support the mechanism and turn off signal output. Keep USB and power connected throughout the update.")
                HStack {
                    Button("Save backup…") { station.save() }.disabled(!station.editable)
                    Button("Turn signal off…") { station.confirmation = .off }
                        .disabled(station.metrics == nil || station.metrics?.source == "Off" || station.dirty)
                    Spacer()
                    Button("Switch mode…") { station.confirmation = .flash }
                        .disabled(!station.editable || station.image == nil || station.metrics?.source != "Off" || station.dirty || station.image?.continuous == station.original?.continuous)
                }
                if let progress = station.progress { ProgressView("Installing firmware. Keep power connected.",value:progress) }
            }
        }.formStyle(.grouped)
    }
    var body: some View {
        VStack(spacing:0) {
            header.padding(22)
            Divider()
            HStack(spacing:8) {
                let info = station.metrics
                metric("Supply",info.map { String(format:"%.2f V",$0.voltage) } ?? "—")
                metric("Current",info.map { String(format:"%.2f A",$0.current) } ?? "—")
                metric("Output",info?.source ?? "—")
                metric("Pulse",info.map { $0.source == "Off" ? "—" : "\($0.pulse) µs" } ?? "—")
                Toggle("Live",isOn:$station.live).toggleStyle(.switch).controlSize(.small)
            }.padding(.horizontal,24).padding(.vertical,14)
            Picker("Panel",selection:$station.page) {
                Text("Servo settings").tag(0)
                Text("Firmware").tag(1)
                Text("Programmer").tag(2)
            }.labelsHidden().pickerStyle(.segmented).padding(.horizontal,22).padding(.bottom,12)
            if station.page == 0 {
                if let binding = Binding($station.draft), station.editable {
                    Editor(servo:binding)
                    HStack {
                        Button("Save backup…") { station.save() }
                        Button("Open .svp…") { station.load() }
                        Button("Defaults…") { station.confirmation = .reset }
                        Spacer()
                        Button("Revert") { station.draft = station.original }.disabled(!station.dirty)
                        Button("Write…") { station.confirmation = .write }.buttonStyle(.borderedProminent).disabled(!station.dirty)
                    }.padding(16)
                } else {
                    ContentUnavailableView {
                        Label(station.original == nil ? "Waiting for MAX MK2" : "Unsupported servo",systemImage:"cable.connector")
                    } description: {
                        Text("Connect the programmer over USB and the servo to its top port. Click Read to load the current settings. Editing stays locked until the model is verified.").frame(maxWidth:420)
                    } actions: {
                        Button("Check programmer") { station.page = 2 }
                        Link("Axon setup guide",destination:URL(string:"https://docs.axon-robotics.com/servos/programmer")!)
                    }
                }
            } else if station.page == 1 { firmware }
            else {
                Form {
                    Section("USB programmer") {
                        LabeledContent("Interface",value:"USB HID  ·  0473 / 13AA")
                        LabeledContent("Signal input",value:station.metrics?.input ?? "—")
                        LabeledContent("Power",value:station.metrics.map { String(format:"%.2f W",$0.voltage * $0.current) } ?? "—")
                        Text("Live refreshes the programmer readings. Click Read after connecting or changing servos.").foregroundStyle(.secondary)
                    }
                    Section("Signal output") {
                        Text("Turning output off may release the servo. Support the mechanism first.")
                        Button("Turn signal off…") { station.confirmation = .off }
                            .disabled(station.metrics == nil || station.metrics?.source == "Off" || station.dirty)
                    }
                    Link("Open Axon’s MK2 setup guide",destination:URL(string:"https://docs.axon-robotics.com/servos/programmer")!)
                }.formStyle(.grouped)
            }
            Divider()
            HStack {
                Image(systemName:station.original == nil ? "info.circle" : "checkmark.circle").foregroundStyle(.secondary)
                Text(station.status).font(.callout).textSelection(.enabled)
                Spacer()
                if station.dirty { Text("Unsaved edits").foregroundStyle(.orange) }
            }.padding(16)
        }
        .frame(minWidth:680,idealWidth:760,minHeight:560,idealHeight:700)
        .disabled(station.busy)
        .onAppear { station.run(.read) }
        .onReceive(timer) { _ in station.poll() }
        .alert(item:$station.confirmation) { action in
            Alert(title:Text(action.rawValue + "?"),message:Text(action.detail),
                  primaryButton:.destructive(Text(action.rawValue)) { station.run(action) },secondaryButton:.cancel())
        }
        .alert("Operation stopped", isPresented:Binding(get:{ station.failure != nil },set:{ if !$0 {station.failure = nil} })) {
            Button("OK") { station.failure = nil }
        } message: { Text(station.failure ?? "") }
    }
}

@main
struct AxonMacApp: App {
    @NSApplicationDelegateAdaptor(Lifecycle.self) var lifecycle
    var body: some Scene {
        Window("MK2 Servo Programmer",id:"main") { Dashboard() }
            .windowResizability(.contentMinSize)
    }
}
