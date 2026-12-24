package biobuzz.station;

import java.awt.*;
import java.awt.geom.*;
import java.util.Locale;
import static biobuzz.station.DriverStation.Phase.*;

/** Resolution-independent artwork. Reference coordinates are the 800 px Driver Hub display. */
final class StationFace {
    static final Color WHITE = Color.WHITE, INK = new Color(0x202020), GREEN = new Color(0x00ba00),
            DARK = new Color(0x003c00), HEADER = new Color(0x105724), BUTTON = new Color(0x006400);
    private final Graphics2D g;
    private final DriverStation ds;
    private final int h, bar, cy;
    private static final Font FONT = new Font("Helvetica Neue", Font.PLAIN, 16);

    private static final Font LIGHT = new Font("HelveticaNeue-Light", Font.PLAIN, 16);
    static int bar(int height) { return 198+(height-450)*7/5; }
    static int center(int height) { return (bar(height)+height)/2-6; }

    StationFace(Graphics2D g, DriverStation ds, int height) {
        this.g = g;
        this.ds = ds;
        h = height;
        bar = bar(h);
        cy = center(h);
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
        g.setRenderingHint(RenderingHints.KEY_FRACTIONALMETRICS, RenderingHints.VALUE_FRACTIONALMETRICS_ON);
    }

    void box(Color c, int x, int y, int w, int height) {
        g.setColor(c);
        g.fillRect(x,y,w,height);
    }

    void circle(Color c, int x, int y, int radius) {
        g.setColor(c);
        g.fillOval(x-radius,y-radius,2*radius,2*radius);
    }

    void polygon(Color c, int... points) {
        Polygon p = new Polygon();
        for (int i=0; i<points.length; i+=2) p.addPoint(points[i],points[i+1]);
        g.setColor(c);
        g.fill(p);
    }

    private void line(Color c, float w, int x, int y, int x2, int y2) {
        g.setColor(c);
        g.setStroke(new BasicStroke(w, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
        g.drawLine(x,y,x2,y2);
    }

    void text(String value, Color c, int x, int y, float size, boolean bold, boolean center, int width) {
        Font font = bold ? FONT.deriveFont(Font.BOLD,size) : LIGHT.deriveFont(size);
        double length = font.getStringBounds(value,g.getFontRenderContext()).getWidth();
        if (length > width) {
            font = font.deriveFont((float)(size*width/length));
            length = width;
        }
        g.setFont(font);
        g.setColor(c);
        g.drawString(value,(float)(center ? x-length/2 : x),y+font.getSize2D()*.34f);
    }

    private void label(String s, int x, int y, int size, int max) {
        text(s,WHITE,x,y,size,true,true,max);
    }

    private void header() {
        box(HEADER,0,0,800,41);
        g.setPaint(new GradientPaint(93,0,new Color(0x00cb00),229,0,HEADER));
        g.fillRect(40,0,192,40);
        polygon(new Color(0x292929),0,0,109,0,69,40,0,40);
        // Interlocked shapes in the header only. Telemetry is plain text.
        line(new Color(0xe6e6e6),4,14,29,40,27);
        line(new Color(0xec222a),4,15,30,20,6);
        line(new Color(0xec222a),4,20,6,39,23);
        line(new Color(0xec222a),4,39,23,16,30);
        g.setStroke(new BasicStroke(4));
        g.setColor(new Color(0x1972af));
        g.drawPolygon(new int[]{35,49,64,49},new int[]{19,5,19,33},4);
        g.setColor(WHITE);
        g.drawOval(24,11,29,17);
        line(new Color(0xec222a),4,20,6,32,17);
        line(new Color(0x1972af),4,35,19,48,6);
        text("P",Color.GRAY,75,10,11,false,false,10);
        label("Robot Connected",188,21,18,167);
        text("Network: 30450-RC",WHITE,466,11,14,true,false,140);
        text("Ping: 0ms - ch 0",WHITE,466,31,14,true,false,143);
        for (int i=0;i<5;i++) box(WHITE,610+5*i,32-(i+1)*5,3,(i+1)*5);
        for (int i=0;i<2;i++) {
            int x=661+50*i;
            label("User "+(i+1),x,31,12,46);
            if (i==0 ? ds.inputs.pad1 : ds.inputs.pad2) {
                g.setColor(WHITE);
                g.fillRoundRect(x-10,5,20,12,7,8);
                box(DARK,x-8,10,6,2);
                box(DARK,x-6,8,2,6);
                circle(DARK,x+4,12,1);
                circle(DARK,x+7,9,1);
            }
        }
        box(HEADER,747,0,53,97);
        for (int i=-1;i<=1;i++) circle(WHITE,774,48+8*i,2);
    }

    private void battery() {
        label("DS: 100%",454,59,14,94);
        box(WHITE,437,74,33,16);
        box(WHITE,470,79,3,6);
        box(DARK,440,76,27,12);
        for(int i=0;i<4;i++) box(WHITE,441+7*i,77,5,10);
        Color charge = Color.getHSBColor((float)Math.max(0,Math.min(.27,(ds.volts-10.2)*.09)),1,.60f);
        box(charge,511,43,234,54);
        g.setColor(WHITE);
        g.fillRoundRect(562,57,55,25,4,4);
        box(WHITE,617,65,4,9);
        box(charge,572,61,41,17);
        box(WHITE,577,69,6,2);
        box(WHITE,600,69,8,2);
        box(WHITE,603,66,2,8);
        text(String.format(Locale.US,"%.2f V",ds.volts),WHITE,670,60,20,false,true,105);
        text(String.format(Locale.US,"( %.2f V )",ds.minimum),WHITE,670,84,12,false,true,103);
    }

    void draw(long now, int scroll) {
        box(DARK,0,0,800,h);
        box(GREEN,0,40,747,3);
        box(GREEN,198,42,3,bar-42);
        box(GREEN,399,42,4,h);
        box(GREEN,508,42,3,55);
        box(GREEN,403,97,397,3);
        box(GREEN,745,0,2,97);
        header();
        battery();
        int mid=(43+bar-54)/2;
        label("Practice Timer",99,mid-12,14,175);
        int seconds = ds.practiceEnd==0 ? 150 : (int)Math.ceil((ds.practiceEnd-now)/1e9);
        label(String.format(Locale.US,"%d:%02d",seconds/60,seconds%60),71,mid+14,25,105);
        circle(WHITE,136,mid+13,13);
        if (ds.practiceEnd == 0) polygon(DARK,133,mid+7,141,mid+13,133,mid+19);
        else box(DARK,132,mid+9,8,8);
        box(WHITE,250,mid-17,19,36);
        box(DARK,252,mid-14,15,28);
        circle(DARK,259,mid+16,1);
        box(WHITE,255,mid-4,9,8);
        box(WHITE,259,mid-10,1,7);
        circle(WHITE,259,mid-10,1);
        circle(DARK,257,mid-1,1);
        circle(DARK,262,mid-1,1);
        box(WHITE,258,mid+3,3,5);
        box(WHITE,256,mid+7,7,2);
        label("BioBuzz",309,mid+1,13,87);
        box(GREEN,0,bar-54,400,54);
        for(int x:new int[]{50,350}) polygon(WHITE,x-24,bar-44,x+24,bar-44,x,bar-9);
        if(ds.selected==null) {
            text("Select OpMode",WHITE,200,bar-38,17,false,true,242);
            text("← Autonomous | TeleOp →",WHITE,200,bar-15,17,false,true,242);
        } else label(ds.selected.name,200,bar-26,17,246);
        controls(now);
        drawTelemetry(scroll);
    }

    private void controls(long now) {
        Shape clip = g.getClip();
        g.clipRect(0,bar,399,h-bar);
        boolean chosen=ds.selected!=null;
        circle(chosen ? new Color(0x005a00) : new Color(0x004900),199,cy,196);
        circle(new Color(0x003d00),178,cy,81-(h-450)/7);
        boolean busy=ds.phase==INITIALIZING || ds.phase==STOPPING;
        circle(chosen && !busy ? WHITE : new Color(0x407a48),178,cy,73-(h-450)/7);
        if (ds.phase==READY) polygon(BUTTON,161,cy-30,213,cy,161,cy+30);
        else if (ds.phase==RUNNING || ds.phase==STOPPING) box(BUTTON,159,cy-19,39,39);
        else text("INIT",chosen?BUTTON:DARK,178,cy,31,true,true,132);
        if (ds.phase==READY || ds.phase==INITIALIZING) {
            circle(WHITE,40,bar+40,28);
            box(BUTTON,32,bar+32,16,16);
        }
        if(chosen) {
            circle(new Color(0x002c00),309,cy-12,38);
            if(ds.timed || ds.phase==RUNNING) {
                int n=ds.seconds(now);
                String clock=n>=60 ? String.format(Locale.US,"%d:%02d",n/60,n%60) : ""+n;
                text(clock,GREEN,309,cy-12,36,false,true,62);
            } else {
                circle(GREEN,309,cy-5,19);
                circle(new Color(0x002c00),309,cy-5,16);
                line(GREEN,3,309,cy-5,309,cy-15);
                line(GREEN,3,309,cy-5,316,cy-5);
                line(GREEN,3,309,cy-25,309,cy-30);
                circle(GREEN,309,cy-32,4);
            }
            g.setColor(ds.timed ? new Color(0x51951b) : new Color(0x002c00));
            g.fillRoundRect(281,cy+35,55,28,28,28);
            circle(ds.phase==RUNNING ? Color.GRAY : WHITE,ds.timed?295:322,cy+49,14);
        }
        if(ds.auto()){
            circle(ds.next==null ? new Color(0x609662) : WHITE,40,h-39,28);
            line(BUTTON,3,29,h-39,29,h-31);
            line(BUTTON,3,51,h-39,51,h-31);
            line(BUTTON,3,29,h-31,51,h-31);
            polygon(BUTTON,33,h-44,40,h-53,47,h-44);
            box(BUTTON,38,h-44,4,8);
            if(ds.next!=null) text("Up Next: "+ds.next.name,WHITE,77,h-28,15,true,false,312);
        }
        g.setClip(clip);
    }

    private void drawTelemetry(int scroll) {
        Shape clip=g.getClip();
        g.clipRect(407,104,389,h-104);
        String status=ds.idle() ? "Status : Robot is stopped" : ds.phase==RUNNING ? "Status : Running" :
                ds.phase==READY ? "Status : Initialized" : ds.phase==STOPPING ? "Status : Stopping" : "Status : Initializing";
        String contents=ds.idle() || ds.telemetry.isEmpty() ? status : ds.telemetry;
        int y=119-scroll;
        g.setColor(WHITE);
        g.setFont(FONT.deriveFont(17f));
        FontMetrics metrics=g.getFontMetrics();
        for(String line : contents.split("\\n")) {
            int pos=0;
            do {
                int end=Math.min(pos+60,line.length());
                while(end>pos+1 && metrics.stringWidth(line.substring(pos,end))>382) end--;
                if(y>84) g.drawString(line.substring(pos,end),408,y+6);
                y+=21;
                pos=end;
            } while(pos<line.length());
        }
        contentHeight=y-119+scroll;
        g.setClip(clip);
    }
    int contentHeight;
}
