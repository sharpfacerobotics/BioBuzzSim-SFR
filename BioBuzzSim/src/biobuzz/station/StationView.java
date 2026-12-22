package biobuzz.station;

import javax.swing.*;
import java.awt.*;
import java.awt.event.*;
import java.util.ArrayList;
import java.util.List;
import static biobuzz.station.StationFace.*;
import static biobuzz.station.DriverStation.Phase.*;

/** One coordinate transform for drawing and hit-testing, including resized desktop windows. */
final class StationView extends JPanel {
    enum Popup { NONE, AUTO, TELE, NEXT, MENU, SETTINGS, CONFIG, INSPECT, ABOUT, MANAGE }
    private static final String[] MENU = {"Settings","Restart Robot","Configure Robot","Program & Manage",
            "Self Inspect","About","Exit"};
    private static final int ROW=59, TITLE=75;
    private final DriverStation ds;
    private final List<StationMode> choices=new ArrayList<>();
    Popup popup=Popup.NONE;
    private int height=450, offset, focus, scroll, maxScroll, dragY, dragOffset;
    private double scale=1;
    private int left, top;
    private boolean dragged;
    private final Color accent=new Color(0x009000);

    StationView(DriverStation station) {
        ds=station;
        setPreferredSize(new Dimension(960,540));
        setBackground(new Color(0x002900));
        setFocusable(true);
        setFocusTraversalKeysEnabled(false);
        MouseAdapter mouse=new MouseAdapter() {
            private int x(MouseEvent e) { return (int)((e.getX()-left)/scale); }
            private int y(MouseEvent e) { return (int)((e.getY()-top)/scale); }
            @Override public void mousePressed(MouseEvent e) {
                requestFocusInWindow();
                dragged=false;
                dragY=y(e);
                dragOffset=offset;
            }
            @Override public void mouseDragged(MouseEvent e) {
                if (picker() && Math.abs(y(e)-dragY)>4) {
                    dragged=true;
                    offset=clamp(dragOffset+dragY-y(e),maxOffset());
                    repaint();
                }
            }
            @Override public void mouseReleased(MouseEvent e) {
                if (!dragged && SwingUtilities.isLeftMouseButton(e)) click(x(e),y(e));
                repaint();
            }
            @Override public void mouseWheelMoved(MouseWheelEvent e) {
                int delta=(int)Math.round(e.getPreciseWheelRotation()*26);
                if (picker()) offset=clamp(offset+delta,maxOffset());
                else if (popup==Popup.NONE && x(e)>400) scroll=clamp(scroll+delta,maxScroll);
                repaint();
            }
        };
        addMouseListener(mouse);
        addMouseWheelListener(mouse);
        addMouseMotionListener(mouse);
        addKeyListener(new KeyAdapter() {
            @Override public void keyPressed(KeyEvent e) {
                int key=e.getKeyCode();
                if (key==KeyEvent.VK_ESCAPE) {
                    if (popup==Popup.NONE) ds.stop(true);
                    else popup=Popup.NONE;
                } else if (picker()) {
                    if (key==KeyEvent.VK_ENTER) choose(focus);
                    else if (key==KeyEvent.VK_DOWN || key==KeyEvent.VK_UP) {
                        focus=clamp(focus+(key==KeyEvent.VK_DOWN?1:-1),choices.size()-1);
                        offset=clamp(Math.max((focus+1)*ROW-listHeight(),Math.min(offset,focus*ROW)),maxOffset());
                    }
                } else if (popup==Popup.NONE && !ds.idle()) ds.inputs.key(key,true);
                repaint();
            }
            @Override public void keyReleased(KeyEvent e) { ds.inputs.key(e.getKeyCode(),false); }
        });
    }

    private int clamp(int n, int max) { return Math.max(0,Math.min(max,n)); }
    private boolean picker() { return popup==Popup.AUTO || popup==Popup.TELE || popup==Popup.NEXT; }
    private int listHeight() { return Math.min(height-60-TITLE,Math.max(1,choices.size())*ROW); }
    private int maxOffset() { return choices.size()*ROW-listHeight(); }
    private int listY() { return (height-TITLE-listHeight())/2+TITLE; }

    void open(Popup kind) {
        ds.inputs.release();
        ds.notice=null;
        popup=kind;
        choices.clear();
        offset=0;
        focus=-1;
        if(picker()) {
            for (StationMode mode:ds.modes) if (mode.auto==(kind==Popup.AUTO)) choices.add(mode);
        }
    }

    void choose(int index) {
        if (index<0 || index>=choices.size()) return;
        if (popup==Popup.NEXT) ds.next=choices.get(index);
        else ds.select(choices.get(index));
        popup=Popup.NONE;
        scroll=0;
    }

    void click(int x, int y) {
        if(picker()) {
            if(x<160 || x>=640 || y<listY()-TITLE || y>=listY()+listHeight()) popup=Popup.NONE;
            else if(y>=listY()) choose((offset+y-listY())/ROW);
            return;
        }
        if (popup==Popup.MENU) {
            popup=Popup.NONE;
            if (x<548 || y<97 || y>=447) return;
            switch ((y-97)/50) {
                case 0: open(Popup.SETTINGS); break;
                case 1: ds.restart(); scroll=0; break;
                case 2: open(Popup.CONFIG); break;
                case 3: open(Popup.MANAGE); break;
                case 4: open(Popup.INSPECT); break;
                case 5: open(Popup.ABOUT); break;
                case 6: ds.shutdown(); break;
            }
            return;
        }
        if(popup!=Popup.NONE) {
            if (popup==Popup.SETTINGS && x>=160 && x<640 && y>=height/2-9 && y<height/2+42 && ds.idle()){
                ds.autoQueue=!ds.autoQueue;
                ds.select(ds.selected);
                ds.toast("Op Mode Auto Queue "+(ds.autoQueue?"enabled":"disabled"));
            }
            popup=Popup.NONE;
            return;
        }
        int bar=bar(height), cy=center(height);
        if (x<0 || y<0 || x>=800 || y>=height) return;
        if (x>=747 && y<97) { open(Popup.MENU); return; }
        if (x>=400) return;
        if (y>=43 && y<bar-54) {
            if (x<200) ds.practiceEnd=ds.practiceEnd==0 ? System.nanoTime()+150_000_000_000L : 0;
            else open(Popup.CONFIG);
        } else if(y>=bar-54 && y<bar) {
            if (ds.idle()) open(x<200?Popup.AUTO:Popup.TELE);
            else ds.toast("Stop the OpMode before selecting another.");
        } else if(y>=bar) {
            if ((ds.phase==READY || ds.phase==INITIALIZING) && Math.hypot(x-40,y-bar-40)<=34) {
                ds.stop(true);
            } else if (ds.auto() && Math.hypot(x-40,y-height+39)<=36) {
                if (ds.next!=null) ds.next=null;
                else open(Popup.NEXT);
            } else if (ds.selected!=null && x>=265 && x<=355 && Math.abs(y-cy)<75 &&
                    (ds.idle() || ds.phase==READY)) ds.timed=!ds.timed;
            else if (Math.hypot(x-178,y-cy)<=78) {
                scroll=0;
                ds.mainAction();
            }
        }
    }

    @Override protected void paintComponent(Graphics canvas) {
        super.paintComponent(canvas);
        Graphics2D g=(Graphics2D)canvas.create();
        try {
            height=450+clamp((int)Math.round(getHeight()*800.0/getWidth())-450,30);
            scale=Math.min(getWidth()/800.0,getHeight()/(double)height);
            left=(int)((getWidth()-800*scale)/2);
            top=(int)((getHeight()-height*scale)/2);
            g.translate(left,top);
            g.scale(scale,scale);
            g.clipRect(0,0,800,height);
            StationFace f=new StationFace(g,ds,height);
            f.draw(System.nanoTime(),scroll);
            maxScroll=Math.max(0,f.contentHeight-height+120);
            scroll=clamp(scroll,maxScroll);
            if (popup==Popup.MENU) {
                for(int i=0;i<MENU.length;i++) {
                    f.box(new Color(0xf4f4f2),548,97+50*i,252,50);
                    f.box(new Color(0xdddddd),548,146+50*i,252,1);
                    f.text(MENU[i],INK,563,122+50*i,18,false,false,220);
                }
            } else if (popup!=Popup.NONE) {
                f.box(new Color(0,0,0,150),0,0,800,height);
                if (picker()) drawList(g,f);
                else drawInfo(f);
            }
            if (ds.notice!=null) drawToast(g,f);
        } finally { g.dispose(); }
    }

    private void drawList(Graphics2D g, StationFace f) {
        int y=listY(), rows=listHeight();
        String title=popup==Popup.AUTO?"Select Autonomous":popup==Popup.TELE?"Select TeleOp":"Preselect TeleOp";
        f.box(WHITE,160,y-TITLE,480,TITLE+rows);
        f.text(title,accent,172,y-41,30,false,false,458);
        f.box(accent,160,y-4,480,4);
        Shape clip=g.getClip();
        g.clipRect(160,y,480,rows);
        if (choices.isEmpty()) f.text("No available OpModes",INK,182,y+28,20,false,false,445);
        for(int i=offset/ROW;i<choices.size();i++) {
            int row=y+i*ROW-offset;
            if (row>=y+rows) break;
            f.box(i==focus ? new Color(0xd4eecd) : new Color(0xf5f5f5),160,row,480,ROW);
            StationMode m=choices.get(i);
            if (i>0) f.box(choices.get(i-1).group.equals(m.group)?new Color(0xd9d9d9):accent,160,row,480,1);
            // Green Java icon, as in the Android selection list.
            Color robot=new Color(0x95c840);
            g.setColor(robot);
            g.fillArc(168,row+18,24,22,0,180);
            g.fillRoundRect(168,row+30,24,12,4,4);
            g.setStroke(new BasicStroke(1));
            g.drawLine(171,row+16,175,row+21);
            g.drawLine(189,row+16,185,row+21);
            f.circle(WHITE,175,row+24,1);
            f.circle(WHITE,185,row+24,1);
            f.text(m.name,INK,212,row+30,21,false,false,413);
        }
        if(maxOffset()>0) {
            int thumb=rows*rows/(rows+maxOffset());
            f.box(new Color(0xa8a8a8),634,y+offset*(rows-thumb)/maxOffset(),4,thumb);
        }
        g.setClip(clip);
    }

    private void drawInfo(StationFace f) {
        String title, first, second;
        switch (popup) {
            case SETTINGS:
                title=MENU[0]; first="Op Mode Auto Queue     "+(ds.autoQueue?"ON":"OFF");
                second=ds.idle() ? "Select the setting to toggle it." : "Stop the OpMode to change settings."; break;
            case CONFIG:
                title=MENU[2]; first="BioBuzz  •  30450-RC";
                second="Simulated hardware  •  BioBuzzSim/tuning.properties"; break;
            case INSPECT:
                title=MENU[4]; first=ds.modes.size()+" registered OpModes";
                second="User 1  "+(ds.inputs.pad1?"Gamepad":"Keyboard")+"     User 2  "+(ds.inputs.pad2?"Gamepad":"Disconnected"); break;
            case MANAGE:
                title=MENU[3]; first="AdvantageScope  •  RLOG  localhost:5800";
                second="Logs are saved in BioBuzzSim/sim-logs."; break;
            default:
                title=MENU[5]; first="Team 30450  •  BioBuzzSim";
                second="Local simulation. Network and DS battery are simulated.";
        }
        int y=height/2;
        f.box(WHITE,160,y-94,480,188);
        f.text(title,accent,175,y-54,27,false,false,445);
        f.box(accent,160,y-16,480,3);
        f.text(first,INK,176,y+14,19,false,false,445);
        f.text(second,INK,176,y+59,16,false,false,445);
    }

    private void drawToast(Graphics2D g, StationFace f) {
        String message=ds.notice.replace('\n',' ');
        int y=(int)(height*.73);
        g.setColor(new Color(248,248,248,226));
        int mid=message.length()>38 ? message.lastIndexOf(' ',Math.min(43,message.length()-1)) : -1;
        int radius=mid>0?45:32, width=Math.min(508,Math.max(275,52+10*Math.min(43,message.length())));
        g.fillRoundRect(400-width/2,y-radius,width,radius*2,50,50);
        if(mid>0) {
            f.text(message.substring(0,mid),INK,425-width/2,y-13,20,false,false,width-50);
            f.text(message.substring(mid+1),INK,425-width/2,y+13,20,false,false,width-50);
        } else f.text(message,INK,400,y,20,false,true,width-46);
    }
}
