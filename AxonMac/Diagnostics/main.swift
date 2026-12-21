import Foundation

// Only read programmer identity, telemetry, and servo information.
do {
    let device = try Programmer()
    try device.identify()
    print("Programmer MK2 responded on 0473:13AA.")
    let t = try device.telemetry()
    print(String(format:"%.2f V  %.2f A  ",t.voltage,t.current) + "Signal output " + t.source)
    let servo = try device.readServo()
    print("Detected",servo.model,servo.mode,"with",servo.bytes.count,"settings bytes.")
    print("ID",servo.id.map { String(format:"%02X",$0) }.joined(separator:" "))
} catch {
    print(error.localizedDescription)
    exit(1)
}
