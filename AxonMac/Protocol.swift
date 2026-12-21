import Foundation

protocol MK2Link {
    func exchange(_ report: [UInt8], accepting: ([UInt8]) -> Bool) throws -> [UInt8]
}

extension Programmer: MK2Link {
    func exchange(_ report: [UInt8], accepting: ([UInt8]) -> Bool) throws -> [UInt8] {
        try send(report)
        return try receive(matching: accepting)
    }
}

struct Telemetry {
    let voltage: Double
    let current: Double
    let pulse: Int
    let source: String
    let input: String
    init(_ r: [UInt8]) {
        func word(_ i: Int) -> Int { Int(r[i]) * 256 + Int(r[i+1]) }
        voltage = Double(word(9)) / 4096 * 3.3 * 5.99
        let amps = Double(word(13)) / 4096 * 3.3 / 0.6
        current = amps < 0.08 ? 0 : min(amps, 5)
        pulse = word(5)
        source = [0:"Off", 1:"USB", 2:"Joystick", 3:"External"][Int(r[15])] ?? "Other"
        input = r[19] == 1 && word(20) > 0 ? String(format:"%d µs at %.1f Hz", word(22), 1e6 / Double(word(20))) : "No input"
    }
}

struct Servo: Equatable {
    let id: [UInt8]
    var bytes: [UInt8]
    var continuous: Bool { id[1] == 0x41 || id[1] == 0x31 }
    var mode: String { continuous ? "Continuous rotation" : "Servo mode" }
    func string(_ start: Int) -> String {
        var chars = Array(bytes[start..<(start+12)])
        while chars.last == 42 || chars.last == 0 { chars.removeLast() }
        return String(decoding: chars, as: UTF8.self)
    }
    var model: String { string(47) }
    var name: String {
        get { string(32) }
        set {
            let text = Array(newValue.utf8.filter { (32...126).contains($0) && $0 != 42 }.prefix(12))
            bytes.replaceSubrange(32..<44, with: text + Array(repeating:42, count:12-text.count))
        }
    }
    var neutral: Int {
        get { Int(Int16(bitPattern: UInt16(bytes[22]) | UInt16(bytes[23]) << 8)) }
        set {
            bytes[22] = UInt8(truncatingIfNeeded:newValue)
            bytes[23] = UInt8(truncatingIfNeeded:newValue >> 8)
        }
    }
    var svp: Data { Data(bytes + [UInt8](repeating:0, count:34) + [86,52]) }

    // Only apply editable fields. Keep calibration, model and reserved data from this unit.
    func importing(_ data: Data) throws -> Servo {
        let raw = Array(data)
        guard raw.count == 95, raw.suffix(2).elementsEqual([86,52]), raw[44..<59] == bytes[44..<59]
        else { throw Problem("Choose a V4 settings file saved from this model and firmware date.") }
        var s = self
        for i in continuous ? [6,15] : [1,2,6,8,9,10,12,13,14,15,16,17,18,22,23] {
            s.bytes[i] = raw[i]
        }
        let mask: UInt8 = continuous ? 1 : 0xd9
        s.bytes[20] = (bytes[20] & ~mask) | (raw[20] & mask)
        s.bytes[26] = (bytes[26] & 0xfe) | (raw[26] & 1)
        if !continuous { s.bytes[32..<44] = raw[32..<44] }
        try s.validate()
        return s
    }

    func validate() throws {
        guard model == "MAXMK2", bytes[6] >= 25 else { throw Problem("Check the model and power limit.") }
        if continuous {
            guard (1...250).contains(bytes[15]) else { throw Problem("Check the CR protection setting.") }
        } else {
            guard (-25...25).contains(neutral), bytes[8] >= 10, bytes[9] >= 10, bytes[1] > 0,
                  [25,50,100,150].contains(bytes[2]), (1...10).contains(bytes[10]) || bytes[10] == 255,
                  bytes[32..<44].allSatisfy({ (32...126).contains($0) }) else {
                throw Problem("Settings are outside the supported range. Read the servo again.")
            }
        }
    }
}

extension MK2Link {
    func identify() throws {
        let r = try exchange([4,0x91]) { $0[4] == 0 }
        guard r[1] == 1, r[5] == 0x22 else { throw Problem("This device did not identify as a Programmer MK2.") }
    }
    func telemetry() throws -> Telemetry {
        let r = try exchange([4,0xaf]) { $0[4] == 0xaf }
        guard r[1] == 1 else { throw Problem("Could not read programmer telemetry.") }
        return Telemetry(r)
    }
    func readServo() throws -> Servo {
        var code: UInt8 = 0
        for attempt in 0..<3 {
            if attempt > 0 { Thread.sleep(forTimeInterval: 0.15) }
            let r = try exchange([4,0x8a,0,0,4]) { $0[4] == 0x8a }
            code = r[1]
            if code != 1 { continue }
            guard r[5] == 0x34, r[7] == 0x22 else { throw Problem("Unexpected servo ID. Programming is locked.") }
            let config = try exchange([4,0xcd,0,0,59]) { $0[4] == 59 }
            guard config[1] == 1, config[5] != 0 else { throw Problem("Servo detected but settings were unavailable.") }
            let s = Servo(id: Array(r[5...8]), bytes: Array(config[5...63]))
            guard !s.model.isEmpty else { throw Problem("Servo returned an empty model name.") }
            return s
        }
        throw Problem(String(format:"Programmer online. No servo detected (0x%02X). Check the top port, then retry Read.",code))
    }
    func verify(_ servo: Servo) throws {
        guard servo.model == "MAXMK2", try readServo() == servo else {
            throw Problem("The servo or its settings changed. Read it again before proceeding.")
        }
    }
    func write(from original: Servo, to edited: Servo) throws -> Servo {
        try edited.validate()
        guard try original.importing(edited.svp) == edited else { throw Problem("Invalid settings change.") }
        try verify(original)
        _ = try exchange([4,0xcb,0,0,44] + edited.bytes) { _ in true }
        Thread.sleep(forTimeInterval: 0.25)
        let check = try readServo()
        guard check == edited else { throw Problem("Read-back differs. Read the actual settings before retrying.") }
        return check
    }
    func reset(_ original: Servo) throws -> Servo {
        try verify(original)
        let ack = try exchange([4,0x5a,0,0,1]) { $0[4] == 0x5a }
        guard ack[5] == 0xaa else { throw Problem("The programmer did not confirm reset.") }
        Thread.sleep(forTimeInterval: 0.3)
        return try readServo()
    }
}

extension MK2Link {
    func disableSignal() throws {
        // Standard range, with zero output period and zero pulse.
        _ = try exchange([4,0xac,0, 0,0, 0,0, 9,196, 1,244, 5,220, 78,32]) { _ in true }
        Thread.sleep(forTimeInterval: 0.2)
        guard try telemetry().source == "Off" else { throw Problem("Signal output has not been confirmed off.") }
    }
}
