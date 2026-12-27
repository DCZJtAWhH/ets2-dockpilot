param(
    [Parameter(Mandatory)][string]$Reference,
    [Parameter(Mandatory)][ValidateRange(1,6)][int]$Row,
    [string]$Image,
    [switch]$Load
)
# Only the verified 3840x2160 Chinese Load Game dialog. Never send keyboard events.
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
if (!('TrialMenu' -as [type])) {
Add-Type -ReferencedAssemblies System.Drawing @'
using System;
using System.Drawing;
using System.Runtime.InteropServices;
public class TrialMenu {
    [DllImport("user32.dll")] static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] static extern bool GetClientRect(IntPtr h, out Rectangle r);
    [DllImport("user32.dll")] static extern bool ClientToScreen(IntPtr h, ref Point p);
    [DllImport("user32.dll")] static extern void mouse_event(int flags,int x,int y,int data,int extra);
    [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
    static void Focus(IntPtr h) {
        if (h==IntPtr.Zero || GetForegroundWindow()!=h) throw new Exception("NOT_FOCUSED");
    }
    public static Bitmap Capture(IntPtr h) {
        Focus(h);
        Rectangle r;
        Point p = new Point();
        if (!GetClientRect(h,out r) || r.Width!=3840 || r.Height!=2160 || !ClientToScreen(h,ref p))
            throw new Exception("UNKNOWN_MENU");
        var b = new Bitmap(3840,2160);
        using(var g=Graphics.FromImage(b)) g.CopyFromScreen(p,Point.Empty,b.Size);
        Focus(h);
        return b;
    }
    // Compare the lit text strokes. Selection changes the background, not the text.
    static bool Match(Bitmap a, Bitmap b, int x,int y,int w,int h,int offset) {
        int count=0, changed=0;
        for(int j=y;j<y+h;j+=2) for(int i=x;i<x+w;i+=2) {
            bool u=a.GetPixel(i,j).R>180, v=b.GetPixel(i,j+offset).R>180;
            if(u || v) count++;
            if(u!=v) changed++;
        }
        return count>80 && changed*100 < count*3;
    }
    public static bool Reload(Bitmap a, Bitmap b) {
        if(a.Width!=3840 || a.Height!=2160 || a.Size!=b.Size) throw new Exception("UNKNOWN_MENU");
        if(Match(a,b,1800,165,240,60,0) && Match(a,b,940,1845,200,65,0)) return false;
        if(Match(a,b,340,40,150,50,0) && Match(a,b,1490,1798,180,65,0) &&
           Match(a,b,1940,1995,315,120,0)) return true;
        throw new Exception("UNKNOWN_MENU");
    }
    public static int Find(Bitmap a,Bitmap b,int row) {
        bool reload=Reload(a,b);
        int dx=reload ? 544 : 0;
        int result=0, top=(reload ? 222 : 268)+238*(row-1);
        for(int k=1;k<=6;k++) {
            int delta=(k-row)*238;
            if(!Match(a,b,1180+dx,top+15,820,65,delta) || !Match(a,b,1620+dx,top+177,415,51,delta)) continue;
            if(result!=0) throw new Exception("AMBIGUOUS_SAVE");
            result=k;
        }
        if(result==0) throw new Exception("AMBIGUOUS_SAVE");
        return result;
    }
    public static void Hover(IntPtr h,int row,bool reload) {
        Focus(h);
        mouse_event(1,-5000,-5000,0,0);
        System.Threading.Thread.Sleep(120);
        Focus(h);
        mouse_event(1,reload ? 1360 : 1000,(int)(((reload ? 101 : 115)+71.4*(row-1))/.41),0,0);
    }
    public static void Load(IntPtr h,Bitmap view,int row,bool reload) {
        int top=(reload ? 222 : 268)+238*(row-1), lit=0, dx=reload ? 544 : 0;
        for(int y=top+30;y<top+190;y+=2) for(int x=1440+dx;x<1620+dx;x+=2)
            if(view.GetPixel(x,y).R>230) lit++;
        if(lit<100 || view.GetPixel(1160+dx,top+110).B<75) throw new Exception("CURSOR_NOT_VERIFIED");
        for(int n=0;n<2;n++) {
            Focus(h);
            mouse_event(2,0,0,0,0);
            System.Threading.Thread.Sleep(40);
            mouse_event(4,0,0,0,0);
            System.Threading.Thread.Sleep(60);
        }
    }
}
'@
}
$expected = [Drawing.Bitmap]::FromFile((Resolve-Path -LiteralPath $Reference).Path)
try {
    if ($Image) {
        $screen = [Drawing.Bitmap]::FromFile((Resolve-Path -LiteralPath $Image).Path)
    } else {
        [void][TrialMenu]::SetProcessDPIAware()
        $handle = (Get-Process eurotrucks2).MainWindowHandle
        $screen = [TrialMenu]::Capture($handle)
    }
    $index = [TrialMenu]::Find($expected,$screen,$Row)
    if ($Load -and !$Image) {
        $reload = [TrialMenu]::Reload($expected,$screen)
        [TrialMenu]::Hover($handle,$index,$reload)
        Start-Sleep -Milliseconds 400
        $screen.Dispose()
        $screen = [TrialMenu]::Capture($handle)
        if ([TrialMenu]::Find($expected,$screen,$Row) -ne $index) { throw 'SAVE_CHANGED' }
        [TrialMenu]::Load($handle,$screen,$index,$reload)
    }
    $index
} finally {
    if ($screen) { $screen.Dispose() }
    $expected.Dispose()
}
