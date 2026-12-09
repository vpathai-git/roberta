// EV3 USB bridge: reads one hex-encoded EV3 message per line on stdin,
// sends it to the brick over USB (HID), prints the reply as hex on stdout.
// Replies: "<hex>" on success, "OK" for no-reply commands, "ERR <reason>" otherwise.
import Foundation
import IOKit.hid

setvbuf(stdout, nil, _IOLBF, 0)

let reportSize = 1024
nonisolated(unsafe) var manager: IOHIDManager? = nil
nonisolated(unsafe) var device: IOHIDDevice? = nil
nonisolated(unsafe) var reply: [UInt8]? = nil
nonisolated(unsafe) var wantCounter: UInt16 = 0
let inputBuffer = UnsafeMutablePointer<UInt8>.allocate(capacity: reportSize)

let onInput: IOHIDReportCallback = { _, _, _, _, _, report, length in
    guard length >= 5 else { return }
    let counter = UInt16(report[2]) | (UInt16(report[3]) << 8)
    guard counter == wantCounter else { return }
    let n = min(length, Int(report[0]) + Int(report[1]) * 256 + 2)
    reply = Array(UnsafeBufferPointer(start: report, count: n))
}

func attach() -> Bool {
    if device != nil { return true }
    // A fresh manager each time picks up a brick that was plugged in later.
    let m = IOHIDManagerCreate(kCFAllocatorDefault, IOOptionBits(kIOHIDOptionsTypeNone))
    IOHIDManagerSetDeviceMatching(m, [kIOHIDVendorIDKey: 0x0694, kIOHIDProductIDKey: 0x0005] as CFDictionary)
    IOHIDManagerOpen(m, IOOptionBits(kIOHIDOptionsTypeNone))
    guard let set = IOHIDManagerCopyDevices(m) as? Set<IOHIDDevice>, let d = set.first else { return false }
    IOHIDDeviceRegisterInputReportCallback(d, inputBuffer, reportSize, onInput, nil)
    IOHIDDeviceScheduleWithRunLoop(d, CFRunLoopGetCurrent(), CFRunLoopMode.defaultMode.rawValue)
    manager = m
    device = d
    return true
}

func parseHex(_ s: String) -> [UInt8]? {
    let t = s.trimmingCharacters(in: .whitespaces)
    guard t.count >= 10, t.count % 2 == 0, t.count <= reportSize * 2 else { return nil }
    var out = [UInt8]()
    var i = t.startIndex
    while i < t.endIndex {
        let j = t.index(i, offsetBy: 2)
        guard let b = UInt8(t[i..<j], radix: 16) else { return nil }
        out.append(b)
        i = j
    }
    return out
}

while let line = readLine() {
    guard let msg = parseHex(line) else { print("ERR badhex"); continue }
    guard attach(), let dev = device else { print("ERR nodevice"); continue }
    wantCounter = UInt16(msg[2]) | (UInt16(msg[3]) << 8)
    reply = nil
    var report = [UInt8](repeating: 0, count: reportSize)
    report.replaceSubrange(0..<msg.count, with: msg)
    let r = IOHIDDeviceSetReport(dev, kIOHIDReportTypeOutput, 0, report, report.count)
    if r != 0 { device = nil; print("ERR send"); continue }
    if msg[4] & 0x80 != 0 { print("OK"); continue }
    let deadline = Date().addingTimeInterval(1.0)
    while reply == nil && Date() < deadline {
        CFRunLoopRunInMode(CFRunLoopMode.defaultMode, 0.05, true)
    }
    if let r = reply {
        print(r.map { String(format: "%02x", $0) }.joined())
    } else {
        device = nil
        print("ERR timeout")
    }
}
