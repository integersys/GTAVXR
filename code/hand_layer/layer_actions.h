#pragma once
#include "../bridge/input.h"
#include <cstring>

namespace gx_layer {

enum Role {
    ROLE_NONE,ROLE_STICK,ROLE_TRIGGER,ROLE_GRIP,ROLE_PRIMARY,ROLE_SECONDARY,ROLE_CLICK,ROLE_MENU,ROLE_GRIP_POSE,ROLE_AIM_POSE
};

inline bool controls_set(const char* actionSetName){
    return actionSetName&&!std::strcmp(actionSetName,"gtavxr_controls");
}

inline Role role_for(const char* actionName){
    if(!actionName)return ROLE_NONE;
    struct Entry {const char* name;Role role;};
    static const Entry table[]={
        {"stick",ROLE_STICK},{"trigger",ROLE_TRIGGER},{"grip",ROLE_GRIP},{"primary",ROLE_PRIMARY},
        {"secondary",ROLE_SECONDARY},{"stick_click",ROLE_CLICK},{"menu",ROLE_MENU},
        {"hand_pose",ROLE_GRIP_POSE},{"aim_pose",ROLE_AIM_POSE}};
    for(const Entry& e:table)if(!std::strcmp(e.name,actionName))return e.role;
    return ROLE_NONE;
}

inline bool pose_role(Role r){return r==ROLE_GRIP_POSE||r==ROLE_AIM_POSE;}

inline uint32_t button_for(Role r,unsigned hand){
    switch(r){
    case ROLE_PRIMARY:return hand?uint32_t(GX_A):uint32_t(GX_X);
    case ROLE_SECONDARY:return hand?uint32_t(GX_B):uint32_t(GX_Y);
    case ROLE_CLICK:return hand?uint32_t(GX_RCLICK):uint32_t(GX_LCLICK);
    case ROLE_MENU:return hand?0u:uint32_t(GX_MENU);
    default:return 0;
    }
}

inline bool hand_active(const GxInput& in,unsigned hand){return hand<2&&(in.active_hands&(1u<<hand))!=0;}

inline bool boolean_value(const GxInput& in,Role r,unsigned hand){
    const uint32_t bit=button_for(r,hand);
    return bit&&(in.buttons&bit)!=0;
}

inline float float_value(const GxInput& in,Role r,unsigned hand){
    if(hand>=2)return 0;
    if(r==ROLE_TRIGGER)return in.trigger[hand];
    if(r==ROLE_GRIP)return in.grip[hand];
    return 0;
}

inline void record_boolean(GxInput& in,Role r,unsigned hand,bool active,bool value){
    if(active)in.active_hands|=1u<<hand;
    if(active&&value)in.buttons|=button_for(r,hand);
}

inline void record_float(GxInput& in,Role r,unsigned hand,bool active,float value){
    if(!active||hand>=2)return;
    in.active_hands|=1u<<hand;
    if(r==ROLE_TRIGGER)in.trigger[hand]=value;
    if(r==ROLE_GRIP)in.grip[hand]=value;
}

inline void record_stick(GxInput& in,unsigned hand,bool active,float x,float y){
    if(!active||hand>=2)return;
    in.active_hands|=1u<<hand;
    in.stick[hand][0]=x;in.stick[hand][1]=y;
}

}
