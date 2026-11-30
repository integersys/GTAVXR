#include "app.h"
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <cairo-xlib.h>
#include <cairo.h>
#include <sys/select.h>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using namespace gx_viewer;

class CairoCanvas:public Canvas {
    cairo_t* cr;

    void set(Color c){cairo_set_source_rgba(cr,c.r,c.g,c.b,c.a);}

    void select(gx_viewer::Font font){
        cairo_select_font_face(cr,font_is_mono(font)?"DejaVu Sans Mono":"Inter",CAIRO_FONT_SLANT_NORMAL,
                               font_is_bold(font)?CAIRO_FONT_WEIGHT_BOLD:CAIRO_FONT_WEIGHT_NORMAL);
        cairo_set_font_size(cr,font_pixels(font));
    }

public:
    explicit CairoCanvas(cairo_t* context):cr(context){
        cairo_font_options_t* fo=cairo_font_options_create();
        cairo_font_options_set_antialias(fo,CAIRO_ANTIALIAS_GRAY);
        cairo_font_options_set_hint_style(fo,CAIRO_HINT_STYLE_SLIGHT);
        cairo_set_font_options(cr,fo);
        cairo_font_options_destroy(fo);
    }

    void fill_rect(float x,float y,float w,float h,Color c)override{
        if(w<=0||h<=0)return;
        set(c);cairo_rectangle(cr,x,y,w,h);cairo_fill(cr);
    }
    void stroke_rect(float x,float y,float w,float h,Color c,float width)override{
        set(c);cairo_set_line_width(cr,width);cairo_rectangle(cr,x,y,w,h);cairo_stroke(cr);
    }
    void line(float x1,float y1,float x2,float y2,Color c,float width)override{
        set(c);cairo_set_line_width(cr,width);cairo_set_line_cap(cr,CAIRO_LINE_CAP_ROUND);
        cairo_move_to(cr,x1,y1);cairo_line_to(cr,x2,y2);cairo_stroke(cr);
    }
    void fill_circle(float x,float y,float r,Color c)override{
        set(c);cairo_new_sub_path(cr);cairo_arc(cr,x,y,r,0,6.283185307);cairo_fill(cr);
    }
    void stroke_circle(float x,float y,float r,Color c,float width)override{
        set(c);cairo_set_line_width(cr,width);cairo_new_sub_path(cr);cairo_arc(cr,x,y,r,0,6.283185307);cairo_stroke(cr);
    }
    void text(float x,float y,float w,const std::string& s,gx_viewer::Font font,Color c,Align align)override{
        if(s.empty())return;
        select(font);
        cairo_text_extents_t e;cairo_text_extents(cr,s.c_str(),&e);
        cairo_font_extents_t fe;cairo_font_extents(cr,&fe);
        float tx=x;
        if(align==ALIGN_CENTER)tx=x+(w-float(e.x_advance))/2;
        else if(align==ALIGN_RIGHT)tx=x+w-float(e.x_advance);
        set(c);
        cairo_move_to(cr,tx,y+fe.ascent);
        cairo_show_text(cr,s.c_str());
        cairo_new_path(cr);
    }
    float text_width(const std::string& s,gx_viewer::Font font)override{
        select(font);
        cairo_text_extents_t e;cairo_text_extents(cr,s.c_str(),&e);
        return float(e.x_advance);
    }
    void clip(float x,float y,float w,float h)override{
        cairo_save(cr);cairo_rectangle(cr,x,y,w,h);cairo_clip(cr);
    }
    void unclip()override{cairo_restore(cr);}
};

double now_seconds(){
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

int snapshot(App& app,const Options& o){
    if(app.simulating())app.advance(o.snapshotSeconds);
    else{
        const double start=now_seconds();
        while(now_seconds()-start<o.snapshotSeconds){app.tick(now_seconds());timespec t{0,10000000};nanosleep(&t,nullptr);}
    }
    app.tick(now_seconds());
    cairo_surface_t* surface=cairo_image_surface_create(CAIRO_FORMAT_ARGB32,o.width,o.height);
    cairo_t* cr=cairo_create(surface);
    CairoCanvas canvas(cr);
    app.draw(canvas,float(o.width),float(o.height));
    cairo_destroy(cr);
    const cairo_status_t status=cairo_surface_write_to_png(surface,o.snapshot.c_str());
    cairo_surface_destroy(surface);
    if(status!=CAIRO_STATUS_SUCCESS){std::fprintf(stderr,"snapshot failed: %s\n",cairo_status_to_string(status));return 1;}
    std::printf("snapshot written: %s\n",o.snapshot.c_str());
    return 0;
}

KeyInput translate(XKeyEvent& event){
    KeyInput k;
    char text[8]={};
    KeySym sym=0;
    const int n=XLookupString(&event,text,sizeof(text),&sym,nullptr);
    k.shift=(event.state&ShiftMask)!=0;
    switch(sym){
    case XK_Tab:case XK_ISO_Left_Tab:k.code=KEY_TAB;return k;
    case XK_Escape:k.code=KEY_ESCAPE;return k;
    case XK_space:k.code=KEY_SPACE;return k;
    case XK_Return:case XK_KP_Enter:k.code=KEY_ENTER;return k;
    case XK_BackSpace:k.code=KEY_BACKSPACE;return k;
    case XK_Left:k.code=KEY_LEFT;return k;
    case XK_Right:k.code=KEY_RIGHT;return k;
    case XK_Up:k.code=KEY_UP;return k;
    case XK_Down:k.code=KEY_DOWN;return k;
    case XK_Page_Up:k.code=KEY_PAGE_UP;return k;
    case XK_Page_Down:k.code=KEY_PAGE_DOWN;return k;
    case XK_F1:k.code=KEY_F1;return k;
    default:break;
    }
    if(n==1){
        char ch=text[0];
        if(ch>='A'&&ch<='Z')ch=char(ch-'A'+'a');
        k.code=KEY_CHAR;k.ch=ch;
    }
    return k;
}

int run_window(App& app,const Options& o){
    Display* display=XOpenDisplay(nullptr);
    if(!display){std::fprintf(stderr,"cannot open the X display; use --snapshot without a display\n");return 1;}
    const int screen=DefaultScreen(display);
    Window window=XCreateSimpleWindow(display,RootWindow(display,screen),0,0,unsigned(o.width),unsigned(o.height),0,0,0x0d0f12);
    XStoreName(display,window,app.simulating()?"GTAVXR hand tracking (simulated)":"GTAVXR hand tracking");
    XSizeHints hints{};hints.flags=PMinSize;hints.min_width=1100;hints.min_height=720;
    XSetWMNormalHints(display,window,&hints);
    XSelectInput(display,window,ExposureMask|KeyPressMask|StructureNotifyMask);
    Atom close=XInternAtom(display,"WM_DELETE_WINDOW",False);
    XSetWMProtocols(display,window,&close,1);
    XMapWindow(display,window);
    int width=o.width,height=o.height;
    cairo_surface_t* surface=cairo_xlib_surface_create(display,window,DefaultVisual(display,screen),width,height);
    const int fd=ConnectionNumber(display);
    double nextFrame=0;
    bool exposed=true;
    while(!app.quitting()){
        while(XPending(display)){
            XEvent event;XNextEvent(display,&event);
            if(event.type==Expose)exposed=true;
            else if(event.type==ConfigureNotify){
                if(event.xconfigure.width!=width||event.xconfigure.height!=height){
                    width=event.xconfigure.width;height=event.xconfigure.height;
                    cairo_xlib_surface_set_size(surface,width,height);
                    exposed=true;
                }
            }else if(event.type==KeyPress)app.key(translate(event.xkey));
            else if(event.type==ClientMessage&&Atom(event.xclient.data.l[0])==close)app.request_quit();
        }
        const double now=now_seconds();
        if(now>=nextFrame){
            app.tick(now);
            if(app.needs_redraw()||exposed){
                cairo_t* cr=cairo_create(surface);
                cairo_push_group(cr);
                CairoCanvas canvas(cr);
                app.draw(canvas,float(width),float(height));
                cairo_pop_group_to_source(cr);
                cairo_paint(cr);
                cairo_destroy(cr);
                cairo_surface_flush(surface);
                XFlush(display);
                exposed=false;
            }
            nextFrame=now+app.frame_interval();
        }
        const double wait=nextFrame-now_seconds();
        if(wait>0&&!XPending(display)){
            fd_set set;FD_ZERO(&set);FD_SET(fd,&set);
            timeval tv{0,long(wait*1e6)};
            select(fd+1,&set,nullptr,nullptr,&tv);
        }
    }
    cairo_surface_destroy(surface);
    XDestroyWindow(display,window);
    XCloseDisplay(display);
    return 0;
}

}

int main(int argc,char** argv){
    std::vector<std::string> args(argv+1,argv+argc);
    const Options o=parse_options(args);
    if(o.usage){std::printf("%s",usage_text());return 0;}
    if(!o.error.empty()){std::fprintf(stderr,"%s\n%s",o.error.c_str(),usage_text());return 2;}
    App app(o);
    if(!o.snapshot.empty())return snapshot(app,o);
    if(o.headless)return run_headless(app,o);
    return run_window(app,o);
}
