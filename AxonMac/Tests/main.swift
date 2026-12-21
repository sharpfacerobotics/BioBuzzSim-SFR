import Foundation

func mustFail(_ action: () throws -> Void) {
    do { try action(); fatalError("Unexpected success") } catch {}
}

final class Simulator: MK2Link {
    var servo = Servo(id:[0x34,0x21,0x22,0],bytes:[
        62,120,25,72,240,47,255,120,250,250,255,220,202,115,82,52,
        104,156,220,10,34,144,0,0,18,0,1,0,20,0,20,0
    ] + Array("0000********".utf8) + [20,8,25] + Array("MAXMK2******".utf8))
    var absent = false, wrongTarget = false, wrongAck = false, ignoreWrite = false
    var sent = [UInt8]()
    var key = [UInt8]()
    var rows = [[UInt8]]()
    func exchange(_ r: [UInt8], accepting: ([UInt8]) -> Bool) throws -> [UInt8] {
        precondition(r[0] == 4 && r.count <= 64)
        sent.append(r[1])
        var out = [UInt8](repeating:0,count:64)
        out[0] = 4
        out[1] = 1
        out[4] = r[1]
        switch r[1] {
        case 0x91: out[4] = 0; out[5] = 34
        case 0xaf: out[9] = 3; out[10] = 242
        case 0x8a:
            if absent { out[1] = 0xfa }
            else { out[5...8] = servo.id[...] }
        case 0xcd: out[4] = 59; out[5...] = servo.bytes[...]
        case 0xcb:
            precondition(r.count == 64 && r[4] == 44)
            if !ignoreWrite { servo.bytes = Array(r.dropFirst(5)) }
        case 0x80: out[5] = 86; out[9] = wrongTarget ? 9 : 8; out[10] = 34
        case 0x81:
            for i in 0..<22 { out[5+i] = UInt8(i) }
            key = (0..<22).map { r[3+$0] ^ UInt8($0) }
        case 0x82:
            precondition(r.count == 25)
            let plain = zip(r.dropFirst(3),key).map { $0 ^ $1 }
            let size = plain[0] == 10 ? 3 : Int(plain[1]) + 6
            let record = Array(plain.prefix(size))
            rows.append(record)
            out[5] = wrongAck ? 0 : (plain[0] == 10 ? 85 : record.last!)
        case 0x83: if !rows.isEmpty { servo = Servo(id:[0x34,servo.continuous ? 0x21 : 0x41,0x22,0],bytes:servo.bytes) }
        default: fatalError("Unexpected command")
        }
        guard accepting(out) else { throw Problem("Unexpected response") }
        return out
    }
}

let sim = Simulator()
try sim.identify()
let telemetry = try sim.telemetry()
precondition(abs(telemetry.voltage - 4.874) < 0.01)
let start = try sim.readServo()
precondition(start.model == "MAXMK2" && start.name == "0000" && start.svp.count == 95)
var change = start
change.name = "Lift"
change.neutral = -12
change.bytes[6] = 175
let imported = try start.importing(change.svp)
precondition(imported == change && imported.neutral == -12)
mustFail { _ = try start.importing(Data()) }
sim.ignoreWrite = true
mustFail { _ = try sim.write(from:start,to:change) }
sim.ignoreWrite = false
let result = try sim.write(from:start,to:change)
precondition(result == change)
mustFail { _ = try sim.write(from:start,to:change) }
print("PASS   SVP, signed offset, stale settings and write verification")

for name in ["CR","Servo"] {
    let url = FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent("Robotics/Axon_MAX_MK2_" + name + "_Mode.sfm")
    var data = try Data(contentsOf:url)
    let image = try Firmware(data)
    let board = Simulator()
    if name == "Servo" { board.servo = Servo(id:[0x34,0x41,0x22,0],bytes:board.servo.bytes) }
    let initial = board.servo
    board.absent = true
    mustFail { try board.update(image,servo:initial) { _ in } }
    precondition(!board.sent.contains(0x80))
    board.absent = false
    board.wrongTarget = true
    mustFail { try board.update(image,servo:initial) { _ in } }
    precondition(!board.sent.contains(0x82))
    board.wrongTarget = false
    board.wrongAck = true
    mustFail { try board.update(image,servo:initial) { _ in } }
    precondition(board.rows.count == 1)
    board.rows = []
    board.wrongAck = false
    try board.update(image,servo:initial) { _ in }
    precondition(board.rows == image.records && board.servo.continuous == image.continuous)
    data[50] ^= 1
    mustFail { _ = try Firmware(data) }
    print("PASS   \(name) simulation, \(image.records.count) records, rejected bad file, disconnected servo, wrong target and bad acknowledgement")
}
