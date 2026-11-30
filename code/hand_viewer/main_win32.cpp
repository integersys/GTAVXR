#include <windows.h>
#include <d2d1.h>
#include <dwrite.h>
#include <shellapi.h>
#include <wincodec.h>
#include "app.h"
#include <cstdio>
#include <string>
#include <vector>

namespace {

using namespace gx_viewer;

template<class T> void release(T*& p){if(p){p->Release();p=nullptr;}}

std::wstring wide(const std::string& text){
    if(text.empty())return std::wstring();
    const int n=MultiByteToWideChar(CP_UTF8,0,text.c_str(),int(text.size()),nullptr,0);
    std::wstring out(size_t(n>0?n:0),L'\0');
    if(n>0)MultiByteToWideChar(CP_UTF8,0,text.c_str(),int(text.size()),out.data(),n);
    return out;
}

std::string narrow(const wchar_t* text){
    const int n=WideCharToMultiByte(CP_UTF8,0,text,-1,nullptr,0,nullptr,nullptr);
    std::string out(size_t(n>1?n-1:0),'\0');
    if(n>1)WideCharToMultiByte(CP_UTF8,0,text,-1,out.data(),n,nullptr,nullptr);
    return out;
}

class Graphics {
public:
    ID2D1Factory* d2d=nullptr;
    IDWriteFactory* dwrite=nullptr;
    IDWriteTextFormat* formats[FONT_COUNT][3]={};

    std::wstring uiFamily=L"Segoe UI";
    std::wstring monoFamily=L"Consolas";

    std::wstring available_family(std::initializer_list<const wchar_t*> preferred){
        IDWriteFontCollection* fonts=nullptr;
        if(FAILED(dwrite->GetSystemFontCollection(&fonts,FALSE))||!fonts)return *preferred.begin();
        std::wstring chosen;
        for(const wchar_t* name:preferred){
            UINT32 index=0;BOOL exists=FALSE;
            if(SUCCEEDED(fonts->FindFamilyName(name,&index,&exists))&&exists){chosen=name;break;}
        }
        if(chosen.empty()&&fonts->GetFontFamilyCount()>0){
            IDWriteFontFamily* family=nullptr;
            IDWriteLocalizedStrings* names=nullptr;
            if(SUCCEEDED(fonts->GetFontFamily(0,&family))&&SUCCEEDED(family->GetFamilyNames(&names))){
                UINT32 length=0;
                if(SUCCEEDED(names->GetStringLength(0,&length))){
                    std::wstring name(length+1,L'\0');
                    if(SUCCEEDED(names->GetString(0,name.data(),length+1))){name.resize(length);chosen=name;}
                }
            }
            release(names);release(family);
        }
        release(fonts);
        return chosen.empty()?std::wstring(*preferred.begin()):chosen;
    }

    bool start(){
        if(FAILED(D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED,&d2d)))return false;
        if(FAILED(DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED,__uuidof(IDWriteFactory),reinterpret_cast<IUnknown**>(&dwrite))))return false;
        uiFamily=available_family({L"Segoe UI",L"Tahoma",L"Arial",L"Liberation Sans",L"DejaVu Sans",L"Noto Sans"});
        monoFamily=available_family({L"Consolas",L"Cascadia Mono",L"Lucida Console",L"Courier New",L"Liberation Mono",L"DejaVu Sans Mono"});
        for(int f=0;f<FONT_COUNT;++f)for(int a=0;a<3;++a){
            const Font font=Font(f);
            IDWriteTextFormat* format=nullptr;
            if(FAILED(dwrite->CreateTextFormat(font_is_mono(font)?monoFamily.c_str():uiFamily.c_str(),nullptr,
                                               font_is_bold(font)?DWRITE_FONT_WEIGHT_SEMI_BOLD:DWRITE_FONT_WEIGHT_NORMAL,
                                               DWRITE_FONT_STYLE_NORMAL,DWRITE_FONT_STRETCH_NORMAL,font_pixels(font)+(font_is_mono(font)?.5f:.5f),L"en-us",&format)))
                return false;
            format->SetTextAlignment(a==ALIGN_CENTER?DWRITE_TEXT_ALIGNMENT_CENTER:(a==ALIGN_RIGHT?DWRITE_TEXT_ALIGNMENT_TRAILING:DWRITE_TEXT_ALIGNMENT_LEADING));
            format->SetWordWrapping(DWRITE_WORD_WRAPPING_NO_WRAP);
            formats[f][a]=format;
        }
        return true;
    }

    ~Graphics(){
        for(auto& row:formats)for(auto*& f:row)release(f);
        release(dwrite);
        release(d2d);
    }
};

class D2DCanvas:public Canvas {
    ID2D1RenderTarget* target;
    Graphics& g;
    ID2D1SolidColorBrush* brush=nullptr;

    ID2D1SolidColorBrush* paint(Color c){
        brush->SetColor(D2D1::ColorF(c.r,c.g,c.b,c.a));
        return brush;
    }

public:
    D2DCanvas(ID2D1RenderTarget* t,Graphics& graphics):target(t),g(graphics){
        target->CreateSolidColorBrush(D2D1::ColorF(1,1,1,1),&brush);
        target->SetTextAntialiasMode(D2D1_TEXT_ANTIALIAS_MODE_GRAYSCALE);
    }
    ~D2DCanvas()override{release(brush);}
    bool ready()const{return brush!=nullptr;}

    void fill_rect(float x,float y,float w,float h,Color c)override{
        if(w<=0||h<=0)return;
        target->FillRectangle(D2D1::RectF(x,y,x+w,y+h),paint(c));
    }
    void stroke_rect(float x,float y,float w,float h,Color c,float width)override{
        target->DrawRectangle(D2D1::RectF(x,y,x+w,y+h),paint(c),width);
    }
    void line(float x1,float y1,float x2,float y2,Color c,float width)override{
        target->DrawLine(D2D1::Point2F(x1,y1),D2D1::Point2F(x2,y2),paint(c),width);
    }
    void fill_circle(float x,float y,float r,Color c)override{
        target->FillEllipse(D2D1::Ellipse(D2D1::Point2F(x,y),r,r),paint(c));
    }
    void stroke_circle(float x,float y,float r,Color c,float width)override{
        target->DrawEllipse(D2D1::Ellipse(D2D1::Point2F(x,y),r,r),paint(c),width);
    }
    void text(float x,float y,float w,const std::string& s,gx_viewer::Font font,Color c,Align align)override{
        if(s.empty())return;
        const std::wstring t=wide(s);
        const float width=w>0?w:4096;
        target->DrawText(t.c_str(),UINT32(t.size()),g.formats[font][align],D2D1::RectF(x,y-1,x+width,y+font_pixels(font)+6),paint(c),
                         D2D1_DRAW_TEXT_OPTIONS_CLIP);
    }
    float text_width(const std::string& s,gx_viewer::Font font)override{
        const std::wstring t=wide(s);
        IDWriteTextLayout* layout=nullptr;
        if(FAILED(g.dwrite->CreateTextLayout(t.c_str(),UINT32(t.size()),g.formats[font][ALIGN_LEFT],4096,64,&layout)))
            return float(s.size())*font_pixels(font)*.55f;
        DWRITE_TEXT_METRICS metrics{};
        layout->GetMetrics(&metrics);
        layout->Release();
        return metrics.widthIncludingTrailingWhitespace;
    }
    void clip(float x,float y,float w,float h)override{
        target->PushAxisAlignedClip(D2D1::RectF(x,y,x+w,y+h),D2D1_ANTIALIAS_MODE_ALIASED);
    }
    void unclip()override{target->PopAxisAlignedClip();}
};

double now_seconds(){
    static LARGE_INTEGER frequency=[]{LARGE_INTEGER f;QueryPerformanceFrequency(&f);return f;}();
    LARGE_INTEGER counter;QueryPerformanceCounter(&counter);
    return double(counter.QuadPart)/double(frequency.QuadPart);
}

void report(const std::string& text){
    const HANDLE out=GetStdHandle(STD_OUTPUT_HANDLE);
    DWORD written=0;
    if(out&&out!=INVALID_HANDLE_VALUE&&WriteFile(out,text.data(),DWORD(text.size()),&written,nullptr))return;
    if(AttachConsole(ATTACH_PARENT_PROCESS)){
        const HANDLE console=CreateFileW(L"CONOUT$",GENERIC_WRITE,FILE_SHARE_WRITE,nullptr,OPEN_EXISTING,0,nullptr);
        if(console!=INVALID_HANDLE_VALUE){WriteFile(console,text.data(),DWORD(text.size()),&written,nullptr);CloseHandle(console);return;}
    }
    OutputDebugStringA(text.c_str());
}

std::string hex(HRESULT value){
    char text[16];
    std::snprintf(text,sizeof(text),"0x%08lx",static_cast<unsigned long>(value));
    return text;
}

int snapshot(App& app,const Options& o,Graphics& g){
    if(app.simulating())app.advance(o.snapshotSeconds);
    else{
        const double start=now_seconds();
        while(now_seconds()-start<o.snapshotSeconds){app.tick(now_seconds());Sleep(10);}
    }
    app.tick(now_seconds());
    IWICImagingFactory* wic=nullptr;
    IWICBitmap* bitmap=nullptr;
    ID2D1RenderTarget* target=nullptr;
    IWICStream* stream=nullptr;
    IWICBitmapEncoder* encoder=nullptr;
    IWICBitmapFrameEncode* frame=nullptr;
    const std::wstring path=wide(o.snapshot);
    std::string failed;
    auto step=[&](HRESULT hr,const char* name){
        if(failed.empty()&&FAILED(hr))failed=std::string(name)+" "+hex(hr);
        return failed.empty();
    };
    if(step(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&wic)),"imaging factory")&&
       step(wic->CreateBitmap(UINT(o.width),UINT(o.height),GUID_WICPixelFormat32bppPBGRA,WICBitmapCacheOnDemand,&bitmap),"bitmap")){
        const D2D1_RENDER_TARGET_PROPERTIES props=D2D1::RenderTargetProperties(D2D1_RENDER_TARGET_TYPE_DEFAULT,
            D2D1::PixelFormat(DXGI_FORMAT_B8G8R8A8_UNORM,D2D1_ALPHA_MODE_PREMULTIPLIED),96,96);
        if(step(g.d2d->CreateWicBitmapRenderTarget(bitmap,props,&target),"render target")){
            target->BeginDraw();
            {
                D2DCanvas canvas(target,g);
                if(canvas.ready())app.draw(canvas,float(o.width),float(o.height));
            }
            step(target->EndDraw(),"draw")&&step(wic->CreateStream(&stream),"stream")&&
                step(stream->InitializeFromFilename(path.c_str(),GENERIC_WRITE),"file")&&
                step(wic->CreateEncoder(GUID_ContainerFormatPng,nullptr,&encoder),"encoder")&&
                step(encoder->Initialize(stream,WICBitmapEncoderNoCache),"encoder setup")&&
                step(encoder->CreateNewFrame(&frame,nullptr),"frame")&&step(frame->Initialize(nullptr),"frame setup")&&
                step(frame->WriteSource(bitmap,nullptr),"write")&&step(frame->Commit(),"frame commit")&&step(encoder->Commit(),"commit");
        }
    }
    release(frame);release(encoder);release(stream);release(target);release(bitmap);release(wic);
    report(failed.empty()?"snapshot written: "+o.snapshot+"\n":"snapshot failed at "+failed+"\n");
    return failed.empty()?0:1;
}

struct Window {
    App* app=nullptr;
    Graphics* graphics=nullptr;
    ID2D1HwndRenderTarget* target=nullptr;
    HWND hwnd=nullptr;
    bool dirty=true;

    void create_target(){
        if(target)return;
        RECT rc;GetClientRect(hwnd,&rc);
        graphics->d2d->CreateHwndRenderTarget(D2D1::RenderTargetProperties(),
            D2D1::HwndRenderTargetProperties(hwnd,D2D1::SizeU(UINT32(rc.right-rc.left),UINT32(rc.bottom-rc.top))),&target);
    }

    void paint(){
        create_target();
        if(!target)return;
        const D2D1_SIZE_F size=target->GetSize();
        target->BeginDraw();
        {
            D2DCanvas canvas(target,*graphics);
            if(canvas.ready())app->draw(canvas,size.width,size.height);
        }
        if(target->EndDraw()==HRESULT(D2DERR_RECREATE_TARGET))release(target);
        dirty=false;
    }
};

KeyInput translate(WPARAM key){
    KeyInput k;
    k.shift=(GetKeyState(VK_SHIFT)&0x8000)!=0;
    switch(key){
    case VK_TAB:k.code=KEY_TAB;return k;
    case VK_ESCAPE:k.code=KEY_ESCAPE;return k;
    case VK_SPACE:k.code=KEY_SPACE;return k;
    case VK_RETURN:k.code=KEY_ENTER;return k;
    case VK_BACK:k.code=KEY_BACKSPACE;return k;
    case VK_LEFT:k.code=KEY_LEFT;return k;
    case VK_RIGHT:k.code=KEY_RIGHT;return k;
    case VK_UP:k.code=KEY_UP;return k;
    case VK_DOWN:k.code=KEY_DOWN;return k;
    case VK_PRIOR:k.code=KEY_PAGE_UP;return k;
    case VK_NEXT:k.code=KEY_PAGE_DOWN;return k;
    case VK_F1:k.code=KEY_F1;return k;
    case VK_OEM_4:k.code=KEY_CHAR;k.ch='[';return k;
    case VK_OEM_6:k.code=KEY_CHAR;k.ch=']';return k;
    default:break;
    }
    if(key>='A'&&key<='Z'){k.code=KEY_CHAR;k.ch=char('a'+(key-'A'));}
    else if(key>='0'&&key<='9'){k.code=KEY_CHAR;k.ch=char(key);}
    return k;
}

LRESULT CALLBACK window_proc(HWND hwnd,UINT message,WPARAM wparam,LPARAM lparam){
    Window* w=reinterpret_cast<Window*>(GetWindowLongPtrW(hwnd,GWLP_USERDATA));
    switch(message){
    case WM_SIZE:
        if(w&&w->target)w->target->Resize(D2D1::SizeU(LOWORD(lparam),HIWORD(lparam)));
        if(w)w->dirty=true;
        return 0;
    case WM_PAINT:{
        PAINTSTRUCT ps;BeginPaint(hwnd,&ps);
        if(w)w->paint();
        EndPaint(hwnd,&ps);
        return 0;
    }
    case WM_ERASEBKGND:return 1;
    case WM_GETMINMAXINFO:{
        auto* info=reinterpret_cast<MINMAXINFO*>(lparam);
        info->ptMinTrackSize.x=1100;info->ptMinTrackSize.y=720;
        return 0;
    }
    case WM_KEYDOWN:
        if(w){w->app->key(translate(wparam));if(w->app->quitting())DestroyWindow(hwnd);}
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProcW(hwnd,message,wparam,lparam);
    }
}

int run_window(App& app,const Options& o,Graphics& g,HINSTANCE instance){
    WNDCLASSW wc{};
    wc.lpfnWndProc=window_proc;wc.hInstance=instance;wc.lpszClassName=L"GTAVXRHandViewer";
    wc.hCursor=LoadCursor(nullptr,IDC_ARROW);
    RegisterClassW(&wc);
    Window window;window.app=&app;window.graphics=&g;
    RECT rc{0,0,o.width,o.height};
    AdjustWindowRect(&rc,WS_OVERLAPPEDWINDOW,FALSE);
    window.hwnd=CreateWindowExW(0,wc.lpszClassName,app.simulating()?L"GTAVXR hand tracking (simulated)":L"GTAVXR hand tracking",
                                WS_OVERLAPPEDWINDOW,CW_USEDEFAULT,CW_USEDEFAULT,rc.right-rc.left,rc.bottom-rc.top,nullptr,nullptr,instance,nullptr);
    if(!window.hwnd)return 1;
    SetWindowLongPtrW(window.hwnd,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(&window));
    ShowWindow(window.hwnd,SW_SHOW);
    double nextFrame=0;
    MSG msg{};
    for(;;){
        while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){
            if(msg.message==WM_QUIT){release(window.target);return int(msg.wParam);}
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        const double now=now_seconds();
        if(now>=nextFrame){
            app.tick(now);
            if(app.needs_redraw()||window.dirty)InvalidateRect(window.hwnd,nullptr,FALSE);
            nextFrame=now+app.frame_interval();
        }
        const double wait=nextFrame-now_seconds();
        MsgWaitForMultipleObjects(0,nullptr,FALSE,wait>0?DWORD(wait*1000):0,QS_ALLINPUT);
    }
}

}

int WINAPI WinMain(HINSTANCE instance,HINSTANCE,LPSTR,int){
    int count=0;
    LPWSTR* argv=CommandLineToArgvW(GetCommandLineW(),&count);
    std::vector<std::string> args;
    for(int k=1;k<count;++k)args.push_back(narrow(argv[k]));
    if(argv)LocalFree(argv);
    const Options o=parse_options(args);
    if(o.usage){report(usage_text());return 0;}
    if(!o.error.empty()){report(o.error+"\n"+usage_text());return 2;}
    CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
    int result=1;
    {
        Graphics graphics;
        App app(o);
        if(o.headless){
            const HANDLE out=GetStdHandle(STD_OUTPUT_HANDLE);
            if((!out||out==INVALID_HANDLE_VALUE)&&AttachConsole(ATTACH_PARENT_PROCESS)){FILE* console=nullptr;freopen_s(&console,"CONOUT$","w",stdout);}
            result=run_headless(app,o);
        }else if(!graphics.start())report("Direct2D or DirectWrite is not available\n");
        else if(!o.snapshot.empty())result=snapshot(app,o,graphics);
        else result=run_window(app,o,graphics,instance);
    }
    CoUninitialize();
    return result;
}
