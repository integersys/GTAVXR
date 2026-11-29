#pragma once
#include "input.h"
#include "hand_gestures.h"

namespace gx_hands {

inline uint32_t hand_button_mask(unsigned hand){
    return hand==0?uint32_t(GX_X|GX_Y|GX_LCLICK|GX_MENU):uint32_t(GX_A|GX_B|GX_RCLICK);
}

inline uint32_t hand_buttons(unsigned hand,const ControllerState& s){
    uint32_t buttons=0;
    if(s.primary)buttons|=hand==0?GX_X:GX_A;
    if(s.secondary)buttons|=hand==0?GX_Y:GX_B;
    if(s.click)buttons|=hand==0?GX_LCLICK:GX_RCLICK;
    if(s.menu&&hand==0)buttons|=GX_MENU;
    return buttons;
}

inline float bounded_axis(float v){return std::isfinite(v)?(v<-1?-1.f:(v>1?1.f:v)):0.f;}
inline float bounded_unit(float v){return std::isfinite(v)?(v<0?0.f:(v>1?1.f:v)):0.f;}

inline void merge(GxInput& input,const ControllerState states[2],unsigned overrideMask){
    if(!(overrideMask&3u))return;
    const bool controllerClicks=(input.reserved&GX_INPUT_BOTH_CLICKS)!=0;
    for(unsigned h=0;h<2;++h){
        if(!(overrideMask&(1u<<h)))continue;
        const ControllerState& s=states[h];
        input.buttons&=~hand_button_mask(h);
        input.active_hands&=~(1u<<h);
        input.stick[h][0]=input.stick[h][1]=0;
        input.trigger[h]=input.grip[h]=0;
        if(!s.active)continue;
        input.active_hands|=1u<<h;
        input.stick[h][0]=bounded_axis(s.stick[0]);
        input.stick[h][1]=bounded_axis(s.stick[1]);
        input.trigger[h]=bounded_unit(s.trigger);
        input.grip[h]=bounded_unit(s.grip);
        input.buttons|=hand_buttons(h,s);
    }
    if((overrideMask&3u)==3u&&states[0].active&&states[1].active&&states[0].sprint)input.buttons|=GX_A;
    bool clicksAvailable=true;
    for(unsigned h=0;h<2;++h){
        if(overrideMask&(1u<<h))clicksAvailable=clicksAvailable&&states[h].active;
        else clicksAvailable=clicksAvailable&&controllerClicks&&(input.active_hands&(1u<<h));
    }
    input.reserved=(input.reserved&~uint32_t(GX_INPUT_BOTH_CLICKS))|(clicksAvailable?uint32_t(GX_INPUT_BOTH_CLICKS):0u);
}

}
