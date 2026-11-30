#pragma once
#include "canvas.h"
#include "simulator.h"
#include "../bridge/hand_diag_channel.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace gx_viewer {

namespace theme {
inline Color background(){return rgb(0x0d0f12);}
inline Color panel(){return rgb(0x14171c);}
inline Color header(){return rgb(0x191d23);}
inline Color grid(){return rgb(0x20252c);}
inline Color border(){return rgb(0x2a3039);}
inline Color text(){return rgb(0xd5dae1);}
inline Color dim(){return rgb(0x8a94a1);}
inline Color faint(){return rgb(0x535c68);}
inline Color accent(){return rgb(0x58b7c6);}
inline Color good(){return rgb(0x6cc274);}
inline Color warn(){return rgb(0xd9a641);}
inline Color bad(){return rgb(0xe0675d);}
inline Color bone(){return rgb(0x8d97a4);}
inline Color axisX(){return rgb(0xc8695f);}
inline Color axisY(){return rgb(0x73b36d);}
inline Color axisZ(){return rgb(0x6f8fd0);}
inline Color grip(){return rgb(0xb48ead);}
inline Color sim(){return rgb(0xe0a63a);}
}

enum Projection {PROJECT_HEAD,PROJECT_TOP,PROJECT_PALM,PROJECT_COUNT};

inline const char* projection_name(int p){
    switch(p){
    case PROJECT_TOP:return "top view";
    case PROJECT_PALM:return "back of hand, palm frame";
    default:return "head view";
    }
}

struct ViewModel {
    const gx_diag::Frame* frame=nullptr;
    bool haveFrame=false;
    bool simulated=false;
    bool publishing=false;
    gx_diag::ReadStatus link=gx_diag::READ_UNAVAILABLE;
    gx_diag::ChannelInfo channel;
    std::string channelName;
    double receivedHz=0;
    double frameAge=0;
    uint32_t status=gx_diag::STATUS_NO_PRODUCER;
    int projection=PROJECT_PALM;
    int selectedHand=1;
    bool paused=false;
    bool help=false;
    const Simulator* sim=nullptr;
    int sequenceCursor=0;
};

inline std::string format(const char* pattern,double value){
    char text[64];
    std::snprintf(text,sizeof(text),pattern,value);
    return text;
}

inline std::string format2(const char* pattern,double a,double b){
    char text[96];
    std::snprintf(text,sizeof(text),pattern,a,b);
    return text;
}

inline std::string format3(const char* pattern,double a,double b,double c){
    char text[128];
    std::snprintf(text,sizeof(text),pattern,a,b,c);
    return text;
}

inline Color status_color(uint32_t status){
    if(status==gx_diag::STATUS_WORKING)return theme::good();
    if(status==gx_diag::STATUS_HANDS_IDLE)return theme::accent();
    if(status==gx_diag::STATUS_CONTROLLERS_ACTIVE||status==gx_diag::STATUS_NO_HANDS||status==gx_diag::STATUS_SESSION_NOT_FOCUSED||
       status==gx_diag::STATUS_DISABLED||status==gx_diag::STATUS_NOT_STARTED)return theme::warn();
    if(status==gx_diag::STATUS_NO_PRODUCER)return theme::dim();
    return theme::bad();
}

inline Color level_color(int level){
    if(level<=gx_hands::LOG_ERROR)return theme::bad();
    if(level==gx_hands::LOG_WARNING)return theme::warn();
    if(level==gx_hands::LOG_INFO)return theme::text();
    return theme::dim();
}

inline const char* session_state_label(uint32_t state){
    static const char* names[]={"unknown","idle","ready","synchronized","visible","focused","stopping","loss pending","exiting"};
    return state<9?names[state]:"unknown";
}

inline const char* phase_label(uint32_t phase){
    switch(phase){
    case gx_hands::TRACKED:return "TRACKED";
    case gx_hands::GRACE:return "GRACE";
    case gx_hands::RELEASING:return "RELEASING";
    default:return "LOST";
    }
}

inline Color phase_color(uint32_t phase){
    switch(phase){
    case gx_hands::TRACKED:return theme::good();
    case gx_hands::GRACE:return theme::warn();
    case gx_hands::RELEASING:return theme::bad();
    default:return theme::faint();
    }
}

inline const char* source_label(uint32_t source){
    switch(source){
    case gx_hands::SOURCE_HANDS:return "HANDS";
    case gx_hands::SOURCE_CONTROLLER:return "CONTROLLER";
    default:return "NONE";
    }
}

inline float badge(Canvas& c,float x,float y,const std::string& label,Color color,bool filled=false){
    const float w=c.text_width(label,FONT_SMALL)+12;
    if(filled)c.fill_rect(x,y,w,16,faded(color,.22f));
    c.stroke_rect(x+.5f,y+.5f,w-1,15,faded(color,.85f),1);
    c.text(x,y+1.5f,w,label,FONT_SMALL,color,ALIGN_CENTER);
    return w;
}

inline void panel(Canvas& c,float x,float y,float w,float h,const std::string& title){
    c.fill_rect(x,y,w,h,theme::panel());
    c.fill_rect(x,y,w,22,theme::header());
    c.line(x,y+22.5f,x+w,y+22.5f,theme::border(),1);
    c.stroke_rect(x+.5f,y+.5f,w-1,h-1,theme::border(),1);
    c.text(x+10,y+4,w-20,title,FONT_UI_BOLD,theme::text(),ALIGN_LEFT);
}

struct Vec2 {float x,y;};

struct Projector {
    Vec3 origin,right,up,forward;
    float cx=0,cy=0,scale=1;
    Vec2 at(Vec3 p)const{
        const Vec3 d=p-origin;
        return Vec2{cx+float(gx_hands::dot(d,right))*scale,cy-float(gx_hands::dot(d,up))*scale};
    }
    float depth(Vec3 p)const{return float(gx_hands::dot(p-origin,forward));}
};

inline Vec3 joint_position(const gx_diag::Joint& j){return vec(j.position[0],j.position[1],j.position[2]);}
inline gx_hands::Quat joint_rotation(const gx_diag::Joint& j){return gx_hands::quat(j.orientation[0],j.orientation[1],j.orientation[2],j.orientation[3]);}
inline Vec3 pose_position(const gx_diag::Pose& p){return vec(p.position[0],p.position[1],p.position[2]);}
inline gx_hands::Quat pose_rotation(const gx_diag::Pose& p){return gx_hands::quat(p.orientation[0],p.orientation[1],p.orientation[2],p.orientation[3]);}

inline bool joint_usable(const gx_diag::Joint& j){
    return (j.flags&gx_diag::JOINT_FINITE)&&(j.flags&gx_diag::JOINT_VALID);
}

inline Projector make_projector(const gx_diag::Frame& f,const gx_diag::Hand& hand,int mode,float cx,float cy,float scale){
    Projector p;
    p.cx=cx;p.cy=cy;p.scale=scale;
    p.origin=joint_position(hand.joints[gx_hands::PALM]);
    gx_hands::Quat head=f.headValid?pose_rotation(f.head):gx_hands::Quat();
    const Vec3 headRight=gx_hands::rotate(head,vec(1,0,0));
    const Vec3 headUp=gx_hands::rotate(head,vec(0,1,0));
    const Vec3 headForward=gx_hands::rotate(head,vec(0,0,-1));
    if(mode==PROJECT_TOP){
        Vec3 flat=headForward;flat.y=0;
        flat=gx_hands::length(flat)>.1?gx_hands::normalized(flat):vec(0,0,-1);
        p.right=gx_hands::normalized(gx_hands::cross(flat,vec(0,1,0)));
        p.up=flat;
        p.forward=vec(0,-1,0);
    }else if(mode==PROJECT_PALM&&joint_usable(hand.joints[gx_hands::PALM])){
        const gx_hands::Quat palm=joint_rotation(hand.joints[gx_hands::PALM]);
        p.right=gx_hands::rotate(palm,vec(1,0,0));
        p.up=gx_hands::rotate(palm,vec(0,0,-1));
        p.forward=gx_hands::rotate(palm,vec(0,-1,0));
    }else{
        p.right=headRight;p.up=headUp;p.forward=headForward;
    }
    return p;
}

inline void draw_axes(Canvas& c,const Projector& p,Vec3 origin,gx_hands::Quat q,float length,float width){
    const Vec2 o=p.at(origin);
    const Vec3 axes[3]={vec(1,0,0),vec(0,1,0),vec(0,0,1)};
    const Color colors[3]={theme::axisX(),theme::axisY(),theme::axisZ()};
    for(int k=0;k<3;++k){
        const Vec2 e=p.at(origin+gx_hands::rotate(q,axes[k])*length);
        c.line(o.x,o.y,e.x,e.y,colors[k],width);
    }
}

inline void draw_dashed(Canvas& c,Vec2 a,Vec2 b,Color color,float width,float dash){
    const float dx=b.x-a.x,dy=b.y-a.y;
    const float length=std::sqrt(dx*dx+dy*dy);
    if(length<1)return;
    const int segments=int(length/dash);
    for(int k=0;k<segments;k+=2){
        const float t0=float(k)/float(segments),t1=float(k+1)/float(segments);
        c.line(a.x+dx*t0,a.y+dy*t0,a.x+dx*t1,a.y+dy*t1,color,width);
    }
}

inline Color finger_color(const gx_diag::Hand& h,int finger){
    if(finger<0){
        if(h.pinchFinger>=0)return h.pinchSuppressed?theme::warn():theme::good();
        return theme::bone();
    }
    if(h.pinchFinger==finger)return h.pinchSuppressed?theme::warn():theme::good();
    if(finger==gx_hands::INDEX&&h.triggerFiring)return theme::warn();
    if(finger!=gx_hands::INDEX&&h.gripOn)return theme::accent();
    if(h.candidateFinger==finger)return faded(theme::good(),.6f);
    return theme::bone();
}

inline void draw_skeleton(Canvas& c,const gx_diag::Frame& f,const gx_diag::Hand& hand,unsigned side,int projection,
                          float x,float y,float w,float h,bool inset=false){
    c.fill_rect(x,y,w,h,rgb(0x101317));
    if(inset)c.stroke_rect(x+.5f,y+.5f,w-1,h-1,theme::border(),1);
    c.clip(x,y,w,h);
    const float cx=x+w*.5f,cy=y+h*(projection==PROJECT_PALM?.64f:.5f);
    const float scale=(w<h?w:h)/(inset?.26f:(projection==PROJECT_PALM?.27f:.23f));
    const float cell=scale*.02f;
    for(int k=-12;k<=12;++k){
        if(std::abs(k*cell)>w)continue;
        c.line(cx+k*cell,y,cx+k*cell,y+h,k?theme::grid():theme::border(),1);
        c.line(x,cy+k*cell,x+w,cy+k*cell,k?theme::grid():theme::border(),1);
    }
    if(!hand.located){
        c.text(x,cy-20,w,"NO HAND DATA",FONT_UI_BOLD,theme::faint(),ALIGN_CENTER);
        c.text(x,cy-2,w,hand.source==gx_hands::SOURCE_CONTROLLER?"physical controller owns this hand":"hand is not visible to the runtime",
               FONT_SMALL,theme::faint(),ALIGN_CENTER);
        c.unclip();
        return;
    }
    if(!joint_usable(hand.joints[gx_hands::PALM])){
        c.text(x,cy-8,w,"PALM JOINT INVALID",FONT_UI_BOLD,theme::bad(),ALIGN_CENTER);
        c.unclip();
        return;
    }
    const Projector p=make_projector(f,hand,projection,cx,cy,scale);
    struct Bone {int a,b,finger;};
    std::vector<Bone> bones;
    bones.push_back({gx_hands::WRIST,gx_hands::THUMB_METACARPAL,-1});
    bones.push_back({gx_hands::THUMB_METACARPAL,gx_hands::THUMB_PROXIMAL,-1});
    bones.push_back({gx_hands::THUMB_PROXIMAL,gx_hands::THUMB_DISTAL,-1});
    bones.push_back({gx_hands::THUMB_DISTAL,gx_hands::THUMB_TIP,-1});
    for(int finger=0;finger<4;++finger){
        const int base=gx_hands::INDEX_METACARPAL+5*finger;
        bones.push_back({gx_hands::WRIST,base,-2});
        for(int k=0;k<4;++k)bones.push_back({base+k,base+k+1,k==0?-2:finger});
    }
    for(int finger=0;finger<3;++finger){
        const int a=gx_hands::INDEX_PROXIMAL+5*finger;
        bones.push_back({a,a+5,-2});
    }
    for(const Bone& b:bones){
        const gx_diag::Joint& ja=hand.joints[b.a];
        const gx_diag::Joint& jb=hand.joints[b.b];
        if(!joint_usable(ja)||!joint_usable(jb))continue;
        const Vec2 a=p.at(joint_position(ja)),e=p.at(joint_position(jb));
        Color color=b.finger==-2?faded(theme::bone(),.55f):finger_color(hand,b.finger);
        const bool inferred=!(ja.flags&gx_diag::JOINT_TRACKED)||!(jb.flags&gx_diag::JOINT_TRACKED);
        if(inferred)draw_dashed(c,a,e,faded(color,.8f),1.5f,4);
        else c.line(a.x,a.y,e.x,e.y,color,b.finger>=-1&&color.r!=theme::bone().r?2.6f:2.f);
    }
    unsigned invalid=0,inferred=0;
    for(unsigned j=0;j<gx_diag::kJointCount;++j){
        const gx_diag::Joint& joint=hand.joints[j];
        const bool finite=(joint.flags&gx_diag::JOINT_FINITE)!=0;
        const bool valid=(joint.flags&gx_diag::JOINT_VALID)!=0;
        const bool tracked=(joint.flags&gx_diag::JOINT_TRACKED)!=0;
        if(!finite||!valid){
            ++invalid;
            if(!finite)continue;
            const Vec2 q=p.at(joint_position(joint));
            c.line(q.x-4,q.y-4,q.x+4,q.y+4,theme::bad(),2);
            c.line(q.x-4,q.y+4,q.x+4,q.y-4,theme::bad(),2);
            continue;
        }
        const Vec2 q=p.at(joint_position(joint));
        const float depth=p.depth(joint_position(joint));
        float r=j==gx_hands::PALM?4.5f:(j==gx_hands::WRIST?4.f:3.f);
        r*=1.f-std::fmax(-.25f,std::fmin(.25f,depth*4));
        if(!tracked){++inferred;c.stroke_circle(q.x,q.y,r,theme::warn(),1.3f);}
        else c.fill_circle(q.x,q.y,r,j==gx_hands::PALM||j==gx_hands::WRIST?theme::text():rgb(0xb9c2cc));
    }
    draw_axes(c,p,joint_position(hand.joints[gx_hands::PALM]),joint_rotation(hand.joints[gx_hands::PALM]),.035f,2);
    if(joint_usable(hand.joints[gx_hands::WRIST]))
        draw_axes(c,p,joint_position(hand.joints[gx_hands::WRIST]),joint_rotation(hand.joints[gx_hands::WRIST]),.022f,1.5f);
    if(hand.grip.valid){
        const Vec2 g=p.at(pose_position(hand.grip));
        const Vec2 tip=p.at(pose_position(hand.grip)+gx_hands::rotate(pose_rotation(hand.grip),vec(0,0,-1))*.06);
        c.stroke_circle(g.x,g.y,5,theme::grip(),1.5f);
        c.line(g.x,g.y,tip.x,tip.y,theme::grip(),1.5f);
    }
    if(hand.aim.valid){
        const Vec2 a=p.at(pose_position(hand.aim));
        const Vec2 tip=p.at(pose_position(hand.aim)+gx_hands::rotate(pose_rotation(hand.aim),vec(0,0,-1))*.11);
        draw_dashed(c,a,tip,theme::accent(),1.5f,5);
        c.fill_circle(a.x,a.y,2.5f,theme::accent());
    }
    if(hand.deliveredGrip.valid){
        const Vec2 d=p.at(pose_position(hand.deliveredGrip));
        c.stroke_rect(d.x-4,d.y-4,8,8,theme::grip(),1.2f);
    }
    c.unclip();
    if(inset){
        c.text(x+4,y+2,w-8,projection_name(projection),FONT_SMALL,theme::faint(),ALIGN_LEFT);
        return;
    }
    const std::string counts=std::to_string(gx_diag::kJointCount-invalid-inferred)+" tracked  "+std::to_string(inferred)+" inferred  "+
        std::to_string(invalid)+" invalid";
    c.text(x+6,y+4,w-12,counts,FONT_MONO_SMALL,invalid?theme::bad():(inferred?theme::warn():theme::dim()),ALIGN_LEFT);
    c.text(x+6,y+4,w-12,std::string(projection_name(projection))+"   grid 2 cm",FONT_SMALL,theme::faint(),ALIGN_RIGHT);
    (void)side;
}

inline void draw_legend(Canvas& c,float x,float y,float w){
    float cx=x;
    auto item=[&](Color color,const char* label,int kind){
        if(kind==0)c.fill_circle(cx+4,y+7,3,color);
        else if(kind==1)c.stroke_circle(cx+4,y+7,3,color,1.3f);
        else if(kind==2){c.line(cx,y+3,cx+8,y+11,color,1.6f);c.line(cx,y+11,cx+8,y+3,color,1.6f);}
        else c.line(cx,y+7,cx+9,y+7,color,2);
        const float labelW=c.text_width(label,FONT_SMALL);
        if(cx+12+labelW>x+w){cx=x+w+1;return;}
        c.text(cx+12,y,labelW+2,label,FONT_SMALL,theme::dim(),ALIGN_LEFT);
        cx+=16+labelW+10;
    };
    item(rgb(0xb9c2cc),"tracked",0);
    item(theme::warn(),"inferred",1);
    item(theme::bad(),"invalid",2);
    item(theme::good(),"pinch",3);
    item(theme::accent(),"grip",3);
    item(theme::grip(),"grip pose",3);
    item(theme::accent(),"aim ray",3);
}

struct Marker {
    float value;
    Color color;
};

inline void meter(Canvas& c,float x,float y,float w,const std::string& label,float value,float low,float high,
                  std::initializer_list<Marker> markers,const std::string& valueText,const std::string& state,Color stateColor,bool active){
    const float labelW=78,stateW=118,valueW=62;
    const float barX=x+labelW,barW=w-labelW-stateW-valueW-8;
    c.text(x,y,labelW,label,FONT_UI,active?theme::text():theme::dim(),ALIGN_LEFT);
    c.fill_rect(barX,y+4,barW,8,rgb(0x0f1215));
    c.stroke_rect(barX+.5f,y+4.5f,barW-1,7,theme::border(),1);
    if(std::isfinite(value)){
        float t=(value-low)/(high-low);
        t=t<0?0:(t>1?1:t);
        c.fill_rect(barX+1,y+5,(barW-2)*t,6,active?faded(stateColor,.85f):faded(theme::dim(),.6f));
    }
    for(const Marker& m:markers){
        float t=(m.value-low)/(high-low);
        if(t<0||t>1)continue;
        const float mx=barX+(barW-1)*t;
        c.line(mx,y+1,mx,y+15,m.color,1.5f);
    }
    c.text(barX+barW+4,y,valueW,valueText,FONT_MONO_SMALL,theme::text(),ALIGN_RIGHT);
    c.text(barX+barW+valueW+10,y,stateW,state,FONT_SMALL,stateColor,ALIGN_LEFT);
}

inline Color block_color(uint32_t block){
    switch(block){
    case gx_hands::PINCH_ACTIVE:return theme::good();
    case gx_hands::PINCH_DEBOUNCE:return theme::accent();
    case gx_hands::PINCH_FAR:case gx_hands::PINCH_NO_DATA:return theme::faint();
    case gx_hands::PINCH_SUPPRESSED:case gx_hands::PINCH_COOLDOWN:case gx_hands::PINCH_OTHER_ACTIVE:return theme::warn();
    default:return theme::bad();
    }
}

inline void draw_gestures(Canvas& c,const gx_diag::Frame& f,const gx_diag::Hand& h,unsigned side,float x,float y,float w,float rowH){
    const gx_diag::Thresholds& t=f.thresholds;
    const bool data=h.featuresValid!=0;
    static const char* fingers[4]={"index","middle","ring","little"};
    static const char* outputs[2][4]={{"trigger","stick","X","Y"},{"trigger","stick","A","B"}};
    float row=y;
    for(int k=0;k<4;++k){
        const float mm=h.pinch[k]*1000;
        const uint32_t block=data?h.fingerBlock[k]:uint32_t(gx_hands::PINCH_NO_DATA);
        std::string state=gx_hands::pinch_block_name(gx_hands::PinchBlock(block));
        if(block==gx_hands::PINCH_ACTIVE)state=std::string("ACTIVE ")+outputs[side][k];
        meter(c,x,row,w,std::string(fingers[k])+" pinch",data?mm:NAN,0,60,
              {{t.pinchActivate*1000,theme::good()},{t.pinchRelease*1000,theme::warn()}},
              data?format("%.1f mm",mm):"-",state,block_color(block),block==gx_hands::PINCH_ACTIVE);
        row+=rowH;
    }
    meter(c,x,row,w,"grip",data?h.gripValue:NAN,0,1,{{t.gripActivate,theme::good()},{t.gripRelease,theme::warn()}},
          data?format("%.2f",h.gripValue):"-",h.gripOn?(h.wheelActive?"ON wheel":"ON"):"off",h.gripOn?theme::accent():theme::faint(),h.gripOn!=0);
    row+=rowH;
    std::string pull=!t.indexPullTrigger?"disabled":(h.triggerFiring?"FIRING":(h.triggerArmed?"armed":(h.gripOn?"wait for open index":"needs grip")));
    meter(c,x,row,w,"index pull",data?h.curl[0]:NAN,0,1,{{t.indexPullFire,theme::good()},{t.indexPullArm,theme::warn()}},
          data?format("%.2f",h.curl[0]):"-",pull,h.triggerFiring?theme::warn():(h.triggerArmed?theme::accent():theme::faint()),h.triggerFiring!=0);
    row+=rowH;
    meter(c,x,row,w,"palm facing",h.facingValid?h.facingAlignment:NAN,-1,1,{{t.palmFacing,theme::good()},{t.palmFacing-.15f,theme::warn()}},
          h.facingValid?format("%+.2f",h.facingAlignment):"-",h.facingOn?(side==0?"ON menu ready":"ON system"):"off",
          h.facingOn?theme::accent():theme::faint(),h.facingOn!=0);
    row+=rowH;
    const float sprintMm=t.sprintDistance*1000,rangeMm=(t.stickDeadzone+t.stickRange)*1000;
    std::string stick=h.stickEngaged?(h.stickHoldClick?"HOLD CLICK":(h.stickDual?"both clicks":(h.stickMoved?"MOVING":"engaged"))):"idle";
    meter(c,x,row,w,"stick drag",h.stickEngaged?h.stickMagnitude*1000:0,0,160,
          {{t.stickDeadzone*1000,theme::warn()},{rangeMm,theme::good()},{sprintMm,theme::bad()}},
          h.stickEngaged?format("%.0f mm",h.stickMagnitude*1000):"-",stick,h.stickEngaged?theme::good():theme::faint(),h.stickEngaged!=0);
    row+=rowH;
    const float held=h.stickEngaged?h.stickHeld*1000:0;
    meter(c,x,row,w,"click time",held,0,t.clickHold*1000*1.2f,{{t.clickTap*1000,theme::accent()},{t.clickHold*1000,theme::good()}},
          h.stickEngaged?format("%.0f ms",held):"-",(h.merged.buttons&gx_diag::BUTTON_CLICK)?"CLICK":(h.stickEngaged&&!h.stickMoved?"tap window":"-"),
          (h.merged.buttons&gx_diag::BUTTON_CLICK)?theme::good():theme::faint(),(h.merged.buttons&gx_diag::BUTTON_CLICK)!=0);
    row+=rowH;
    if(side==0){
        meter(c,x,row,w,"menu hold",h.menuCandidate?h.menuHeld*1000:0,0,t.menuHold*1000*1.5f,{{t.menuHold*1000,theme::good()}},
              h.menuCandidate?format("%.0f ms",h.menuHeld*1000):"-",(h.gesture.buttons&gx_diag::BUTTON_MENU)?"MENU":(h.menuCandidate?"holding":"palm + index pinch"),
              (h.gesture.buttons&gx_diag::BUTTON_MENU)?theme::good():theme::faint(),(h.gesture.buttons&gx_diag::BUTTON_MENU)!=0);
    }else{
        meter(c,x,row,w,"menu hold",0,0,1,{},"-","left hand only",theme::faint(),false);
    }
    row+=rowH;
    c.text(x,row,78,"shoulder",FONT_UI,h.inShoulderZone?theme::text():theme::dim(),ALIGN_LEFT);
    c.text(x+78,row,w-78,h.wheelActive?"WHEEL ACTIVE  (drag selects, index pull clicks)":(h.inShoulderZone?"in zone  (grip opens the wheel)":
           (t.shoulderWheel?"outside zone":"disabled")),FONT_SMALL,h.wheelActive?theme::good():(h.inShoulderZone?theme::accent():theme::faint()),ALIGN_LEFT);
    row+=rowH;
    c.text(x,row,78,"curl",FONT_UI,theme::dim(),ALIGN_LEFT);
    const float cw=(w-78)/4;
    for(int k=0;k<4;++k){
        const float bx=x+78+cw*k;
        c.text(bx,row,22,std::string(1,"IMRL"[k]),FONT_SMALL,theme::dim(),ALIGN_LEFT);
        c.fill_rect(bx+12,row+4,cw-52,8,rgb(0x0f1215));
        if(data)c.fill_rect(bx+12,row+4,(cw-52)*h.curl[k],8,faded(theme::bone(),.8f));
        c.text(bx+cw-40,row,36,data?format("%.2f",h.curl[k]):"-",FONT_MONO_SMALL,theme::text(),ALIGN_RIGHT);
    }
    row+=rowH;
    std::string notes;
    if(h.blockedUntilOpen)notes+="pinches wait for an open hand  ";
    if(h.cooldownRemaining>0)notes+=format("cooldown %.0f ms  ",h.cooldownRemaining*1000);
    if(h.candidateFinger>=0&&h.pinchFinger<0)notes+=std::string("candidate ")+fingers[h.candidateFinger]+"  ";
    if(h.sampleProblem!=gx_hands::SAMPLE_OK&&h.located)
        notes+=std::string("invalid data: ")+gx_hands::sample_problem_name(gx_hands::SampleProblem(h.sampleProblem))+" joint "+std::to_string(h.problemJoint);
    if(!notes.empty())c.text(x,row,w,notes,FONT_SMALL,h.sampleProblem!=gx_hands::SAMPLE_OK&&h.located?theme::bad():theme::warn(),ALIGN_LEFT);
}

inline void vertical_bar(Canvas& c,float x,float y,float h,const char* label,float value,float ghost,Color color){
    c.fill_rect(x,y,12,h,rgb(0x0f1215));
    c.stroke_rect(x+.5f,y+.5f,11,h-1,theme::border(),1);
    float v=value<0?0:(value>1?1:value);
    c.fill_rect(x+1,y+h-1-(h-2)*v,10,(h-2)*v,color);
    if(ghost>=0&&std::abs(ghost-value)>.02f){
        const float gy=y+h-1-(h-2)*(ghost<0?0:(ghost>1?1:ghost));
        c.line(x-2,gy,x+14,gy,theme::warn(),1.5f);
    }
    c.text(x-10,y+h+2,32,label,FONT_SMALL,theme::dim(),ALIGN_CENTER);
    c.text(x-14,y-15,40,format("%.2f",value),FONT_MONO_SMALL,theme::text(),ALIGN_CENTER);
}

inline void button_box(Canvas& c,float x,float y,float w,const char* label,bool on,Color color){
    c.fill_rect(x,y,w,18,on?faded(color,.85f):rgb(0x0f1215));
    c.stroke_rect(x+.5f,y+.5f,w-1,17,on?color:theme::border(),1);
    c.text(x,y+2,w,label,FONT_SMALL,on?rgb(0x0d0f12):theme::dim(),ALIGN_CENTER);
}

inline void draw_controller(Canvas& c,const gx_diag::Frame& f,unsigned side,float x,float y,float w){
    const gx_diag::Hand& h=f.hands[side];
    const gx_diag::Controller& m=h.merged;
    const bool fromHands=h.source==gx_hands::SOURCE_HANDS;
    c.text(x,y,w,side?"RIGHT":"LEFT",FONT_UI_BOLD,theme::text(),ALIGN_LEFT);
    Color sourceColor=fromHands?theme::good():(h.source==gx_hands::SOURCE_CONTROLLER?theme::warn():theme::faint());
    c.text(x,y,w,source_label(h.source),FONT_SMALL,sourceColor,ALIGN_RIGHT);
    const float top=y+38;
    vertical_bar(c,x+8,top,74,"trig",m.trigger,fromHands?-1:h.gesture.trigger,fromHands?theme::good():theme::warn());
    vertical_bar(c,x+40,top,74,"grip",m.grip,fromHands?-1:h.gesture.grip,fromHands?theme::accent():theme::warn());
    const float r=36,sx=x+w-r-10,sy=top+r+1;
    c.fill_circle(sx,sy,r,rgb(0x0f1215));
    c.stroke_circle(sx,sy,r,theme::border(),1.2f);
    c.stroke_circle(sx,sy,r*.5f,theme::grid(),1);
    c.line(sx-r,sy,sx+r,sy,theme::grid(),1);
    c.line(sx,sy-r,sx,sy+r,theme::grid(),1);
    if(h.physical.active&&!fromHands){
        c.stroke_circle(sx+h.physical.stick[0]*r,sy-h.physical.stick[1]*r,5,theme::warn(),1.2f);
    }
    if(!fromHands&&(h.gesture.stick[0]!=0||h.gesture.stick[1]!=0))
        c.stroke_circle(sx+h.gesture.stick[0]*r,sy-h.gesture.stick[1]*r,4,theme::faint(),1);
    const float dx=sx+m.stick[0]*r,dy=sy-m.stick[1]*r;
    c.line(sx,sy,dx,dy,faded(theme::accent(),.7f),1.5f);
    c.fill_circle(dx,dy,5,m.active?theme::accent():theme::faint());
    c.text(sx-r,sy+r+3,2*r,format2("%+.2f %+.2f",m.stick[0],m.stick[1]),FONT_MONO_SMALL,theme::text(),ALIGN_CENTER);
    const float by=top+r*2+22;
    const float bw=(w-12)/4;
    const bool released=h.phase==gx_hands::RELEASING;
    if(side==0){
        const float b3=(w-12)/3;
        button_box(c,x,by,b3-4,"X",m.buttons&gx_diag::BUTTON_PRIMARY,theme::good());
        button_box(c,x+b3,by,b3-4,"Y",m.buttons&gx_diag::BUTTON_SECONDARY,theme::good());
        button_box(c,x+b3*2,by,b3-4,"L3",m.buttons&gx_diag::BUTTON_CLICK,theme::good());
        button_box(c,x,by+22,b3-4,"MENU",m.buttons&gx_diag::BUTTON_MENU,theme::good());
        button_box(c,x+b3,by+22,b3-4,"SPRINT",(m.buttons&gx_diag::BUTTON_SPRINT)!=0,theme::warn());
        button_box(c,x+b3*2,by+22,b3-4,"RELEASED",released,theme::bad());
    }else{
        const float b3=(w-12)/3;
        button_box(c,x,by,b3-4,"A",m.buttons&gx_diag::BUTTON_PRIMARY,theme::good());
        button_box(c,x+b3,by,b3-4,"B",m.buttons&gx_diag::BUTTON_SECONDARY,theme::good());
        button_box(c,x+b3*2,by,b3-4,"R3",m.buttons&gx_diag::BUTTON_CLICK,theme::good());
        button_box(c,x,by+22,b3*2-4,"L3 + R3 BOTH",f.dualPhase==gx_hands::DUAL_ACTIVE,theme::good());
        button_box(c,x+b3*2,by+22,b3-4,"RELEASED",released,theme::bad());
    }
    (void)bw;
    if(released)
        c.text(x,by+44,w,"tracking lost: inputs forced to zero",FONT_SMALL,theme::bad(),ALIGN_LEFT);
    else if(h.source==gx_hands::SOURCE_CONTROLLER&&h.controllerWins)
        c.text(x,by+44,w,"physical controller took over",FONT_SMALL,theme::warn(),ALIGN_LEFT);
    else if(h.physical.active&&fromHands)
        c.text(x,by+44,w,"controller idle, optical hands own input",FONT_SMALL,theme::dim(),ALIGN_LEFT);
}

inline void kv(Canvas& c,float x,float& y,float w,const std::string& key,const std::string& value,Color color){
    c.text(x,y,92,key,FONT_SMALL,theme::dim(),ALIGN_LEFT);
    c.clip(x+92,y-2,w-92,16);
    c.text(x+92,y,w-92,value,FONT_MONO_SMALL,color,ALIGN_LEFT);
    c.unclip();
    y+=15;
}

inline std::string version_text(uint64_t v){
    return std::to_string((v>>48)&0xffff)+"."+std::to_string((v>>32)&0xffff)+"."+std::to_string(v&0xffffffff);
}

inline void draw_technical(Canvas& c,const ViewModel& m,float x,float y,float w,float h){
    panel(c,x,y,w,h,"RUNTIME AND PIPELINE");
    const gx_diag::Frame* f=m.haveFrame?m.frame:nullptr;
    float ly=y+30;
    const float lx=x+10,lw=w-20;
    const float limit=y+h-4;
    auto kv=[&](Canvas& canvas,float kx,float& ky,float kw,const std::string& key,const std::string& value,Color color){
        if(ky+15>limit)return;
        gx_viewer::kv(canvas,kx,ky,kw,key,value,color);
    };
    auto note=[&](const char* text){
        if(ly+15>limit)return;
        c.text(lx,ly,lw,text,FONT_SMALL,theme::dim(),ALIGN_LEFT);
        ly+=15;
    };
    if(f){
        kv(c,lx,ly,lw,"runtime",std::string(f->runtimeName)+"  "+version_text(f->runtimeVersion),theme::text());
        kv(c,lx,ly,lw,"hand tracking",std::string("extension ")+(f->trackingEnabled?"enabled":(f->trackingOffered?"offered only":"missing"))+
           ", system "+(f->systemSupports?"supports it":"no support"),f->trackingEnabled&&f->systemSupports?theme::good():theme::bad());
        kv(c,lx,ly,lw,"trackers",std::string(gx_hands::tracker_status_name(gx_hands::TrackerStatus(f->trackerStatus)))+
           (f->trackerResult?" result "+std::to_string(f->trackerResult):"")+", data source "+
           (f->dataSourceEnabled?"on":(f->dataSourceOffered?"offered":"off")),f->trackerStatus==gx_hands::TRACKER_READY?theme::good():theme::bad());
        kv(c,lx,ly,lw,"session",std::string(session_state_label(f->sessionState))+(f->live?", input live":", input paused")+
           (f->inVehicle?", vehicle":"")+(f->inMenu?", menu":""),f->live?theme::good():theme::warn());
        kv(c,lx,ly,lw,"settings",std::string(f->settingsPresent?"loaded":"missing")+(f->thresholds.enabled?", enabled":", disabled")+
           ", log "+gx_hands::level_name(gx_hands::LogLevel(f->logLevel)),f->thresholds.enabled?theme::text():theme::warn());
        kv(c,lx,ly,lw,"update rate",format("%.1f Hz",f->frameHz)+format2("   tracking L %.1f  R %.1f Hz",f->hands[0].trackingHz,f->hands[1].trackingHz),
           theme::text());
        auto age=[](const gx_diag::Hand& hand){return hand.lastValidAge<0?std::string("never"):format("%.0f ms",hand.lastValidAge*1000);};
        kv(c,lx,ly,lw,"last valid",std::string("L ")+age(f->hands[0])+"   R "+age(f->hands[1]),theme::text());
        kv(c,lx,ly,lw,"gesture time",format3("%.1f us   avg %.1f   max %.1f",f->gestureMicros,f->gestureMicrosAverage,f->gestureMicrosMax),theme::text());
        kv(c,lx,ly,lw,"ownership",std::string("L ")+source_label(f->hands[0].source)+"   R "+source_label(f->hands[1].source)+
           "   releases L "+std::to_string(f->hands[0].forcedReleases)+"  R "+std::to_string(f->hands[1].forcedReleases),theme::text());
    }else{
        kv(c,lx,ly,lw,"runtime","no data",theme::faint());
        kv(c,lx,ly,lw,"channel",m.channelName,theme::dim());
        ly+=4;
        note("Register the API layer, set enabled=1 and diagnostics=1 in hand-tracking.ini,");
        note("then start GTAVXR. This window connects on its own and can stay open.");
        note("Run with --simulate to test without a headset.");
        ly+=4;
    }
    const bool connected=m.simulated||m.link==gx_diag::READ_OK||m.link==gx_diag::READ_UNCHANGED;
    std::string link=m.simulated?(m.publishing?"simulation, publishing to the live channel":"simulation inside this window"):gx_diag::read_status_name(m.link);
    if(!m.simulated&&m.channel.writerPid)link+=", producer pid "+std::to_string(m.channel.writerPid)+format("   heartbeat %.0f ms",double(m.channel.heartbeatAgeMicros)/1000);
    kv(c,lx,ly,lw,"link",link,connected?theme::good():(m.link==gx_diag::READ_STALE?theme::bad():theme::warn()));
    if(!m.simulated)
        kv(c,lx,ly,lw,"received",format2("%.1f frames/s   last %.0f ms ago",m.receivedHz,m.frameAge*1000)+"   published "+
           std::to_string(m.channel.publishCount),theme::text());
    float ey=ly+6;
    if(!f||ey+30>limit)return;
    c.line(x+8,ey-2,x+w-8,ey-2,theme::grid(),1);
    c.text(lx,ey,lw,"RECENT EVENTS",FONT_SMALL,theme::faint(),ALIGN_LEFT);
    ey+=15;
    c.clip(x+2,ey,w-4,y+h-ey-2);
    const unsigned visible=unsigned((limit-ey)/14);
    std::vector<const gx_diag::Event*> list;
    for(unsigned k=0;k<gx_diag::kEventSlots&&list.size()<visible;++k){
        const uint64_t serial=f->eventSerial-k;
        if(serial==0||serial>f->eventSerial)break;
        const gx_diag::Event& e=f->events[(serial-1)%gx_diag::kEventSlots];
        if(e.serial!=serial)break;
        list.push_back(&e);
    }
    for(const gx_diag::Event* e:list){
        const char* tag=e->hand==0?"L":(e->hand==1?"R":"-");
        c.text(lx,ey,26,tag,FONT_MONO_SMALL,theme::faint(),ALIGN_LEFT);
        c.text(lx+16,ey,lw-16,e->text,FONT_MONO_SMALL,level_color(e->level),ALIGN_LEFT);
        ey+=14;
    }
    c.unclip();
}

inline void draw_simulation(Canvas& c,const ViewModel& m,float x,float y,float w,float h){
    panel(c,x,y,w,h,"SIMULATED INPUT");
    const Simulator& sim=*m.sim;
    float ly=y+30;
    const SimHand& s=sim.hand(unsigned(m.selectedHand));
    c.text(x+10,ly,w-20,std::string("selected hand: ")+(m.selectedHand?"RIGHT":"LEFT"),FONT_UI_BOLD,theme::sim(),ALIGN_LEFT);
    c.text(x+10,ly,w-20,m.paused?"PAUSED":"",FONT_UI_BOLD,theme::warn(),ALIGN_RIGHT);
    ly+=18;
    std::string pinch=s.pinchRequest>=0?gx_hands::finger_name(s.pinchRequest):"none";
    kv(c,x+10,ly,w-20,"pinch target",pinch,theme::text());
    kv(c,x+10,ly,w-20,"curl targets",format2("I %.1f  M %.1f",s.curlTarget[0],s.curlTarget[1])+format2("  R %.1f  L %.1f",s.curlTarget[2],s.curlTarget[3]),theme::text());
    kv(c,x+10,ly,w-20,"placement",std::string(placement_name(s.placement))+format3("  offset %+.2f %+.2f %+.2f",s.offsetTarget.x,s.offsetTarget.y,s.offsetTarget.z),theme::text());
    kv(c,x+10,ly,w-20,"tracking",std::string(s.tracked?"visible":"LOST")+"   invalid: "+invalid_mode_name(s.invalid),
       s.tracked&&!s.invalid?theme::text():theme::warn());
    kv(c,x+10,ly,w-20,"controller",std::string(s.controller?"IN HAND":"on the table")+(sim.data_source()?"   data source ext on":"   data source ext off"),
       s.controller?theme::warn():theme::text());
    ly+=4;
    c.text(x+10,ly,w-20,"SEQUENCES  ([ ] select, Enter run, X stop)",FONT_SMALL,theme::faint(),ALIGN_LEFT);
    ly+=16;
    const auto& scripts=sim.sequences();
    if(sim.running()>=0){
        const Sequence& seq=scripts[size_t(sim.running())];
        const float t=float(sim.sequence_time()/seq.duration);
        c.text(x+10,ly,w-20,seq.description,FONT_SMALL,theme::good(),ALIGN_LEFT);
        c.fill_rect(x+10,ly+15,w-20,3,rgb(0x0f1215));
        c.fill_rect(x+10,ly+15,(w-20)*(t>1?1:t),3,theme::good());
    }else if(m.sequenceCursor>=0&&size_t(m.sequenceCursor)<scripts.size()){
        c.text(x+10,ly,w-20,scripts[size_t(m.sequenceCursor)].description,FONT_SMALL,theme::dim(),ALIGN_LEFT);
    }
    ly+=22;
    const auto& list=sim.sequences();
    const float colW=(w-20)/2;
    const unsigned rows=unsigned((list.size()+1)/2);
    for(size_t k=0;k<list.size();++k){
        const float cx=x+10+colW*float(k/rows);
        const float cy=ly+14*float(k%rows);
        const bool running=sim.running()==int(k);
        const bool cursor=m.sequenceCursor==int(k);
        if(cursor)c.fill_rect(cx-3,cy-1,colW-6,14,faded(theme::sim(),.15f));
        c.text(cx,cy,colW-8,(running?"> ":"  ")+list[k].name,FONT_SMALL,running?theme::good():(cursor?theme::sim():theme::dim()),ALIGN_LEFT);
    }
}

inline void draw_hand_panel(Canvas& c,const ViewModel& m,unsigned side,float x,float y,float w,float h){
    const gx_diag::Frame* f=m.haveFrame?m.frame:nullptr;
    panel(c,x,y,w,h,side?"RIGHT HAND":"LEFT HAND");
    if(m.simulated&&m.selectedHand==int(side))c.fill_rect(x+1,y+1,3,21,theme::sim());
    if(!f){
        c.text(x,y+h*.45f,w,"waiting for data",FONT_UI,theme::faint(),ALIGN_CENTER);
        return;
    }
    const gx_diag::Hand& hand=f->hands[side];
    float bx=x+w-8;
    const std::string phase=phase_label(hand.phase);
    bx-=c.text_width(phase,FONT_SMALL)+12;
    badge(c,bx,y+3,phase,phase_color(hand.phase),true);
    const std::string source=source_label(hand.source);
    bx-=c.text_width(source,FONT_SMALL)+18;
    badge(c,bx,y+3,source,hand.source==gx_hands::SOURCE_HANDS?theme::good():(hand.source==gx_hands::SOURCE_CONTROLLER?theme::warn():theme::faint()));
    const std::string rate=format("%.0f Hz",hand.trackingHz);
    bx-=c.text_width(rate,FONT_MONO_SMALL)+14;
    c.text(bx,y+5,c.text_width(rate,FONT_MONO_SMALL)+4,rate,FONT_MONO_SMALL,theme::dim(),ALIGN_LEFT);
    const float skeletonH=h*.52f;
    const float sx=x+8,sy=y+30,sw=w-16;
    draw_skeleton(c,*f,hand,side,m.projection,sx,sy,sw,skeletonH);
    const float iw=sw*.34f,ih=skeletonH*.38f;
    draw_skeleton(c,*f,hand,side,m.projection==PROJECT_TOP?PROJECT_HEAD:PROJECT_TOP,sx+sw-iw-6,sy+skeletonH-ih-6,iw,ih,true);
    float ty=sy+skeletonH+4;
    draw_legend(c,sx,ty,sw);
    ty+=18;
    if(hand.located&&joint_usable(hand.joints[gx_hands::PALM])){
        const gx_diag::Joint& palm=hand.joints[gx_hands::PALM];
        const gx_diag::Joint& wrist=hand.joints[gx_hands::WRIST];
        const Vec3 normal=gx_hands::rotate(joint_rotation(palm),vec(0,-1,0));
        c.text(sx,ty,sw,format3("palm   %+.3f %+.3f %+.3f m",palm.position[0],palm.position[1],palm.position[2])+
               format3("   normal %+.2f %+.2f %+.2f",normal.x,normal.y,normal.z),FONT_MONO_SMALL,theme::dim(),ALIGN_LEFT);
        ty+=14;
        const Vec3 along=gx_hands::rotate(joint_rotation(wrist),vec(0,0,-1));
        c.text(sx,ty,sw,format3("wrist  %+.3f %+.3f %+.3f m",wrist.position[0],wrist.position[1],wrist.position[2])+
               format3("   forward %+.2f %+.2f %+.2f",along.x,along.y,along.z),FONT_MONO_SMALL,theme::dim(),ALIGN_LEFT);
    }else{
        c.text(sx,ty,sw,"palm and wrist unavailable",FONT_MONO_SMALL,theme::faint(),ALIGN_LEFT);
        ty+=14;
    }
    ty+=20;
    c.line(x+8,ty-4,x+w-8,ty-4,theme::grid(),1);
    const float remaining=y+h-ty-6;
    const float rowH=remaining/13.f>17?17:remaining/13.f;
    draw_gestures(c,*f,hand,side,sx,ty,sw,rowH);
}

inline void draw_header(Canvas& c,const ViewModel& m,float w){
    c.fill_rect(0,0,w,36,rgb(0x101317));
    c.line(0,35.5f,w,35.5f,theme::border(),1);
    c.text(12,10,300,"GTAVXR HAND TRACKING",FONT_TITLE,theme::text(),ALIGN_LEFT);
    float x=12+c.text_width("GTAVXR HAND TRACKING",FONT_TITLE)+16;
    const gx_diag::Frame* f=m.haveFrame?m.frame:nullptr;
    const bool simulatedData=m.simulated||(f&&f->source==gx_diag::SOURCE_SIMULATION);
    const bool frozen=!m.simulated&&m.link==gx_diag::READ_STALE;
    if(frozen){
        x+=badge(c,x,10,"PRODUCER STOPPED",theme::bad(),true)+8;
        if(simulatedData)x+=badge(c,x,10,"SIMULATED DATA",theme::sim(),true)+8;
        c.fill_circle(x+5,18,4,theme::bad());
        c.text(x+14,10,w-x-260,"No new data: the producer was closed, paused or crashed. Showing the last frame.",FONT_UI_BOLD,theme::bad(),ALIGN_LEFT);
        c.text(w-250,11,238,f?("frame "+std::to_string(f->frame)):"",FONT_MONO_SMALL,theme::dim(),ALIGN_RIGHT);
        return;
    }
    if(simulatedData)x+=badge(c,x,10,m.simulated?"SIMULATED DATA":"SIMULATED DATA FROM ANOTHER PROCESS",theme::sim(),true)+8;
    else if(f&&(m.link==gx_diag::READ_OK||m.link==gx_diag::READ_UNCHANGED))
        x+=badge(c,x,10,std::string("LIVE  ")+gx_diag::source_name(f->source),theme::good(),true)+8;
    else x+=badge(c,x,10,m.link==gx_diag::READ_STALE?"LIVE  PRODUCER STOPPED":"NOT CONNECTED",m.link==gx_diag::READ_STALE?theme::bad():theme::faint(),true)+8;
    const Color sc=status_color(m.status);
    c.fill_circle(x+5,18,4,sc);
    c.text(x+14,10,w-x-260,gx_diag::status_text(m.status),FONT_UI_BOLD,sc,ALIGN_LEFT);
    std::string right=f?("frame "+std::to_string(f->frame)):"";
    if(m.paused)right="PAUSED   "+right;
    c.text(w-250,11,238,right,FONT_MONO_SMALL,theme::dim(),ALIGN_RIGHT);
}

inline void draw_footer(Canvas& c,const ViewModel& m,float w,float h){
    c.fill_rect(0,h-22,w,22,rgb(0x101317));
    c.line(0,h-22.5f,w,h-22.5f,theme::border(),1);
    const char* keys=m.simulated?
        "Tab hand   1-4 curl   Q W E R pinch   G grip   F index pull   arrows/PgUp/PgDn move   C center   M palm to face   "
        "S shoulder   T tracking   I invalid data   K controller   D data source   Space pause   V view   H help":
        "V view   P pause   H help   Esc quit";
    c.text(10,h-18,w-20,keys,FONT_SMALL,theme::dim(),ALIGN_LEFT);
}

inline void draw_help(Canvas& c,const ViewModel& m,float w,float h){
    const float pw=560,ph=m.simulated?430:250,px=(w-pw)/2,py=(h-ph)/2;
    c.fill_rect(0,0,w,h,faded(theme::background(),.6f));
    panel(c,px,py,pw,ph,"KEYS");
    float y=py+32;
    auto line=[&](const char* key,const char* text){
        c.text(px+14,y,120,key,FONT_MONO_SMALL,theme::accent(),ALIGN_LEFT);
        c.text(px+140,y,pw-150,text,FONT_SMALL,theme::text(),ALIGN_LEFT);
        y+=17;
    };
    line("V","cycle skeleton view: head, top, palm frame");
    line("P / Space","pause the display");
    line("H / F1","show or hide this help");
    line("Esc","quit");
    if(m.simulated){
        y+=6;
        line("Tab","select the left or right hand");
        line("1 2 3 4","curl index, middle, ring, little finger");
        line("Q W E R","thumb pinch with index, middle, ring, little");
        line("G / F","grip (three fingers) / index pull");
        line("arrows","move the hand left, right, forward, back (Shift: 5 cm)");
        line("PgUp PgDn","move the hand up or down");
        line("C / Z","center the hand / reset both hands");
        line("M / S","palm toward the face / hand over the shoulder");
        line("T / I","lose tracking / cycle invalid joint data");
        line("K / D","pick up a physical controller / data source extension");
        line("[ ] Enter X","choose, run and stop scripted sequences");
    }
}

inline void draw_view(Canvas& c,const ViewModel& m,float w,float h){
    c.fill_rect(0,0,w,h,theme::background());
    draw_header(c,m,w);
    const float top=44,bottom=h-28,gap=8;
    const float side=(w-gap*4)*.355f;
    const float center=w-gap*4-side*2;
    const float lx=gap,cx=lx+side+gap,rx=cx+center+gap;
    const float H=bottom-top;
    draw_hand_panel(c,m,0,lx,top,side,H);
    draw_hand_panel(c,m,1,rx,top,side,H);
    const float controllerH=212;
    panel(c,cx,top,center,controllerH,"VIRTUAL CONTROLLER  (what GTAVXR receives)");
    if(m.haveFrame&&m.frame){
        const float half=(center-30)/2;
        draw_controller(c,*m.frame,0,cx+10,top+30,half);
        draw_controller(c,*m.frame,1,cx+20+half,top+30,half);
    }
    float below=top+controllerH+gap;
    if(m.simulated&&m.sim){
        const float simH=268;
        draw_simulation(c,m,cx,below,center,simH);
        below+=simH+gap;
    }
    draw_technical(c,m,cx,below,center,bottom-below);
    draw_footer(c,m,w,h);
    if(m.help)draw_help(c,m,w,h);
}

}
