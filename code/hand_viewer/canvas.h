#pragma once
#include <cstdint>
#include <string>

namespace gx_viewer {

struct Color {
    float r=0,g=0,b=0,a=1;
};

inline Color rgb(uint32_t hex,float alpha=1){
    Color c;
    c.r=float((hex>>16)&255)/255.f;
    c.g=float((hex>>8)&255)/255.f;
    c.b=float(hex&255)/255.f;
    c.a=alpha;
    return c;
}

inline Color faded(Color c,float alpha){c.a*=alpha;return c;}

enum Font {FONT_UI,FONT_UI_BOLD,FONT_SMALL,FONT_MONO,FONT_MONO_SMALL,FONT_TITLE,FONT_COUNT};
enum Align {ALIGN_LEFT,ALIGN_CENTER,ALIGN_RIGHT};

inline float font_pixels(Font font){
    switch(font){
    case FONT_TITLE:return 14.f;
    case FONT_UI_BOLD:return 12.f;
    case FONT_UI:return 12.f;
    case FONT_SMALL:return 10.5f;
    case FONT_MONO:return 11.5f;
    case FONT_MONO_SMALL:return 10.f;
    default:return 12.f;
    }
}

inline bool font_is_mono(Font font){return font==FONT_MONO||font==FONT_MONO_SMALL;}
inline bool font_is_bold(Font font){return font==FONT_UI_BOLD||font==FONT_TITLE;}

class Canvas {
public:
    virtual ~Canvas()=default;
    virtual void fill_rect(float x,float y,float w,float h,Color c)=0;
    virtual void stroke_rect(float x,float y,float w,float h,Color c,float width)=0;
    virtual void line(float x1,float y1,float x2,float y2,Color c,float width)=0;
    virtual void fill_circle(float x,float y,float r,Color c)=0;
    virtual void stroke_circle(float x,float y,float r,Color c,float width)=0;
    virtual void text(float x,float y,float w,const std::string& s,Font font,Color c,Align align)=0;
    virtual float text_width(const std::string& s,Font font)=0;
    virtual void clip(float x,float y,float w,float h)=0;
    virtual void unclip()=0;
};

}
