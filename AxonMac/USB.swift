import Foundation
import IOKit.hid

struct Problem: LocalizedError {
    let message: String
    init(_ message: String) { self.message = message }
    var errorDescription: String? { message }
}

final class Programmer {
    private let manager = IOHIDManagerCreate(kCFAllocatorDefault, 0)
    private let device: IOHIDDevice
    private var queue: [[UInt8]] = []
    private lazy var buffer = UnsafeMutablePointer<UInt8>.allocate(capacity: 64)
    private var opened = false

    init() throws {
        let filter: [String: Int] = [kIOHIDVendorIDKey: 0x473, kIOHIDProductIDKey: 0x13aa,
                                     kIOHIDPrimaryUsagePageKey: 0xff00, kIOHIDPrimaryUsageKey: 1]
        IOHIDManagerSetDeviceMatching(manager, filter as CFDictionary)
        guard let devices = IOHIDManagerCopyDevices(manager) as? Set<IOHIDDevice>, let found = devices.first
        else { throw Problem("Connect the MK2 programmer with a USB data cable.") }
        guard devices.count == 1 else { throw Problem("Connect just one programmer.") }
        device = found
        let result = IOHIDDeviceOpen(device, 0)
        guard result == 0 else { throw Problem(String(format: "Cannot open programmer (0x%08x). Close other USB tools and reconnect.", result)) }
        opened = true
        IOHIDDeviceRegisterInputReportCallback(device, buffer, 64, { context, result, _, _, id, data, count in
            guard let context, result == 0, id == 4, count == 64, data[0] == 4 else { return }
            let usb = Unmanaged<Programmer>.fromOpaque(context).takeUnretainedValue()
            if usb.queue.count >= 100 { usb.queue.removeFirst() }
            usb.queue.append(Array(UnsafeBufferPointer(start: data, count: count)))
        }, Unmanaged.passUnretained(self).toOpaque())
        IOHIDDeviceScheduleWithRunLoop(device, CFRunLoopGetCurrent(), CFRunLoopMode.defaultMode.rawValue)
    }
    deinit {
        if opened {
            IOHIDDeviceUnscheduleFromRunLoop(device, CFRunLoopGetCurrent(), CFRunLoopMode.defaultMode.rawValue)
            IOHIDDeviceClose(device, 0)
        }
        if opened { buffer.deallocate() }
    }
    func send(_ bytes: [UInt8]) throws {
        guard bytes.first == 4, bytes.count <= 64 else { throw Problem("Invalid report.") }
        let report = bytes + [UInt8](repeating: 0, count: 64 - bytes.count)
        queue.removeAll()
        let result = IOHIDDeviceSetReport(device, kIOHIDReportTypeOutput, 4, report, report.count)
        guard result == 0 else { throw Problem(String(format: "USB transfer failed (0x%08x).", result)) }
    }
    func receive(timeout: Double = 1.2, matching: ([UInt8]) -> Bool) throws -> [UInt8] {
        let deadline = ProcessInfo.processInfo.systemUptime + timeout
        repeat {
            while !queue.isEmpty {
                let packet = queue.removeFirst()
                if matching(packet) { return packet }
            }
            CFRunLoopRunInMode(.defaultMode, 0.01, true)
        } while ProcessInfo.processInfo.systemUptime < deadline
        throw Problem("No response. Check the programmer and servo connections.")
    }
}
