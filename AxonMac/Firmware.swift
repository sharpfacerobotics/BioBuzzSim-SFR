import Foundation
import CommonCrypto
import CryptoKit

struct Firmware {
    let continuous: Bool
    let records: [[UInt8]]
    let digest: String
    var title: String { continuous ? "Continuous rotation" : "Servo mode" }

    init(_ data: Data) throws {
        digest = SHA256.hash(data: data).map { String(format:"%02x",$0) }.joined()
        // Restrict updates to the two original MAX MK2 images supplied with this build.
        switch digest {
        case "eb6874e2769f8475ca5ab3bc42c6e3de2078171587809bd73246b5a626241587": continuous = true
        case "2ac8e4541a90ff28e447f65cd6b39f6fe7e4d27a01f542c3944d496d3b5b1d77": continuous = false
        default: throw Problem("Unrecognized firmware. Use the original MAX MK2 Servo or CR file from Robotics.")
        }
        let key: [UInt8] = [119,11,172,217,40,1,206,138,48,45,162,16,205,36,141,31]
        let encrypted = Array(data.dropFirst(16))
        var clear = [UInt8](repeating:0,count:encrypted.count)
        var count = 0
        let status = CCCrypt(CCOperation(kCCDecrypt), CCAlgorithm(kCCAlgorithmAES), 0,
                             key, key.count, nil, encrypted, encrypted.count, &clear, encrypted.count, &count)
        guard status == kCCSuccess, count == encrypted.count else { throw Problem("Cannot decode firmware.") }
        let lines = String(decoding:clear.prefix(while:{$0 != 0}),as:UTF8.self).split(whereSeparator: \.isNewline)
        let invalid = Problem("Invalid MAX MK2 firmware structure.")
        guard lines.first == "@0822MAXMK2", lines.last == ":00000001FF" else { throw invalid }
        var packets = [[UInt8]]()
        var addresses = Set<Int>()
        var nextPage = 0x400
        for line in lines.dropFirst().dropLast() {
            var hex = line.dropFirst()
            var row = [UInt8]()
            while !hex.isEmpty {
                guard hex.count >= 2, let b = UInt8(hex.prefix(2), radix:16) else { throw invalid }
                row.append(b)
                hex = hex.dropFirst(2)
            }
            if line.first == "$" {
                guard row.count == 2, Int(row[0])*256 + Int(row[1]) == nextPage, nextPage <= 0x1c00 else { throw invalid }
                nextPage += 512
                packets.append([10] + row)
            } else {
                guard nextPage == 0x1e00, line.first == ":", (6...21).contains(row.count),
                      Int(row[0]) == row.count - 5, row[3] == 0, row.reduce(0, &+) == 0 else { throw invalid }
                let start = Int(row[1])*256 + Int(row[2])
                for a in start..<(start + Int(row[0])) {
                    guard (0x400..<0x1e00).contains(a), addresses.insert(a).inserted else { throw invalid }
                }
                packets.append([58] + row)
            }
        }
        guard addresses.count == (continuous ? 4526 : 6007) else { throw invalid }
        records = packets
    }
}

extension MK2Link {
    func update(_ image: Firmware, servo: Servo, progress: (Double) -> Void) throws {
        try verify(servo)
        guard image.continuous != servo.continuous else { throw Problem("This mode is already active.") }
        guard try telemetry().source == "Off" else { throw Problem("Turn signal output off before updating.") }
        let end: [UInt8] = [4,0x83,22,0,0,255,85,170]
        let boot = try exchange([4,0x80,4,1,2,3,4]) { _ in true }
        guard boot[5] == 86, boot[9] == 8, boot[10] == 0x22 else {
            _ = try? exchange(end) { _ in true }
            throw Problem("Bootloader did not confirm the firmware target. No erase requested.")
        }
        let nonce = (0..<22).map { _ in UInt8.random(in: 0...255) }
        let reply = try exchange([4,0x81,22] + nonce) { _ in true }
        let seed = (0..<22).map { nonce[$0] ^ reply[$0+5] }
        for (i, row) in image.records.enumerated() {
            var payload = row
            while payload.count < 22 { payload.append(UInt8.random(in: 0...255)) }
            let encoded = zip(payload,seed).map { $0 ^ $1 }
            let ack = try exchange([4,0x82,22] + encoded) { _ in true }
            let expected: UInt8 = row[0] == 10 ? 0x55 : row.last!
            guard ack[5] == expected else {
                throw Problem("Unexpected firmware reply at packet \(i+1). Keep power connected and contact Axon support.")
            }
            progress(Double(i+1)/Double(image.records.count))
        }
        _ = try exchange(end) { _ in true }
        Thread.sleep(forTimeInterval: 1)
        let s = try readServo()
        guard s.model == servo.model, s.continuous == image.continuous else {
            throw Problem("Transfer finished but the new mode could not be confirmed.")
        }
    }
}
