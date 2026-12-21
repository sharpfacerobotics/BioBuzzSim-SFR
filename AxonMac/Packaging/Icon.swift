import AppKit

for pt in [16,32,128,256,512] {
    for scale in 1...2 {
        let size = pt * scale
        let image = NSBitmapImageRep(bitmapDataPlanes:nil,pixelsWide:size,pixelsHigh:size,bitsPerSample:8,samplesPerPixel:4,hasAlpha:true,isPlanar:false,colorSpaceName:.deviceRGB,bytesPerRow:0,bitsPerPixel:0)!
        let graphics = NSGraphicsContext(bitmapImageRep:image)!
        NSGraphicsContext.current = graphics
        graphics.cgContext.scaleBy(x:CGFloat(size)/1024,y:CGFloat(size)/1024)
        let rect = NSBezierPath(roundedRect:NSRect(x:88,y:88,width:848,height:848),xRadius:190,yRadius:190)
        let dark = NSColor(srgbRed:0.035,green:0.085,blue:0.165,alpha:1)
        let teal = NSColor(srgbRed:0.08,green:0.89,blue:0.78,alpha:1)
        NSGradient(starting:NSColor(srgbRed:0.09,green:0.25,blue:0.34,alpha:1),ending:dark)!.draw(in:rect,angle:-80)
        let arc = NSBezierPath()
        arc.appendArc(withCenter:CGPoint(x:512,y:485),radius:288,startAngle:-36,endAngle:216)
        arc.lineCapStyle = .round
        arc.lineWidth = 76
        teal.setStroke()
        arc.stroke()
        let needle = NSBezierPath()
        needle.move(to:CGPoint(x:512,y:485))
        needle.line(to:CGPoint(x:647,y:620))
        needle.lineCapStyle = .round
        needle.lineWidth = 65
        NSColor.white.setStroke()
        needle.stroke()
        NSColor.white.setFill()
        NSBezierPath(ovalIn:NSRect(x:426,y:399,width:172,height:172)).fill()
        dark.setFill()
        NSBezierPath(ovalIn:NSRect(x:477,y:450,width:70,height:70)).fill()
        let bar = NSBezierPath(roundedRect:NSRect(x:364,y:240,width:296,height:48),xRadius:24,yRadius:24)
        teal.setFill()
        bar.fill()
        graphics.flushGraphics()
        NSGraphicsContext.current = nil
        let file = "icon_\(pt)x\(pt)" + (scale == 2 ? "@2x" : "") + ".png"
        try image.representation(using:.png,properties:[:])!.write(to:URL(fileURLWithPath:CommandLine.arguments[1]).appendingPathComponent(file))
    }
}

func length(_ n: Int) -> Data {
    var value = UInt32(n).bigEndian
    return withUnsafeBytes(of: &value) { Data($0) }
}
var chunks = Data()
for (type, file) in [("icp4","16x16"),("ic11","16x16@2x"),("icp5","32x32"),("ic12","32x32@2x"),
                     ("ic07","128x128"),("ic13","128x128@2x"),("ic08","256x256"),("ic14","256x256@2x"),
                     ("ic09","512x512"),("ic10","512x512@2x")] {
    let data = try Data(contentsOf:URL(fileURLWithPath:CommandLine.arguments[1]+"/icon_"+file+".png"))
    chunks += Data(type.utf8) + length(data.count + 8) + data
}
let icon = Data("icns".utf8) + length(chunks.count+8) + chunks
try icon.write(to:URL(fileURLWithPath:CommandLine.arguments[2]))
