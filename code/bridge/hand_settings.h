#pragma once
#include "hand_log.h"
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>

namespace gx_hands {

struct Settings {
    bool enabled=false;
    bool indexPullTrigger=true;
    bool shoulderWheel=true;
    bool leftStickVertical=false;
    bool rightStickVertical=true;
    double smoothing=.40;
    double pinchActivateMeters=.020;
    double pinchReleaseMeters=.032;
    double pinchFullMeters=.008;
    double pinchSeparationMeters=.006;
    double pinchCooldownSeconds=.08;
    double gripActivate=.60;
    double gripRelease=.40;
    double indexPullFire=.70;
    double indexPullArm=.35;
    double stickDeadzoneMeters=.015;
    double stickRangeMeters=.070;
    double sprintDistanceMeters=.110;
    double clickTapSeconds=.30;
    double clickHoldSeconds=.60;
    double clickPulseSeconds=.08;
    double dualClickWindowSeconds=.25;
    double dualClickHoldSeconds=.35;
    double menuHoldSeconds=.25;
    double palmFacing=.55;
    double trackingGraceSeconds=.10;
    double releaseSeconds=.30;
    double debounceSeconds=.03;
    double posePitchDegrees=0;
    double poseForwardMeters=0;
    LogLevel logLevel=LOG_INFO;
    double logMaxKilobytes=4096;
    bool diagnostics=true;
};

struct ParseReport {
    unsigned accepted=0;
    unsigned rejected=0;
};

inline std::string trimmed(const std::string& text) {
    size_t first=0;
    while(first<text.size()&&std::isspace(static_cast<unsigned char>(text[first])))++first;
    size_t last=text.size();
    while(last>first&&std::isspace(static_cast<unsigned char>(text[last-1])))--last;
    return text.substr(first,last-first);
}

inline std::string lowered(std::string text) {
    for(char& c:text)c=static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return text;
}

inline bool parse_number(const std::string& text,double& value) {
    if(text.empty())return false;
    char* end=nullptr;
    const double parsed=std::strtod(text.c_str(),&end);
    if(!end||*end!=0||!std::isfinite(parsed))return false;
    value=parsed;
    return true;
}

inline bool parse_switch(const std::string& text,bool& value) {
    const std::string word=lowered(text);
    if(word=="1"||word=="true"||word=="on"||word=="yes"){value=true;return true;}
    if(word=="0"||word=="false"||word=="off"||word=="no"){value=false;return true;}
    return false;
}

inline bool parse_axis(const std::string& text,bool& vertical) {
    const std::string word=lowered(text);
    if(word=="vertical"){vertical=true;return true;}
    if(word=="horizontal"){vertical=false;return true;}
    return false;
}

inline bool parse_log_level(const std::string& text,LogLevel& level) {
    return parse_level(lowered(text),level);
}

inline bool assign_bounded(const std::string& text,double scale,double low,double high,double& target) {
    double value=0;
    if(!parse_number(text,value))return false;
    if(value<low||value>high)return false;
    target=value*scale;
    return true;
}

inline bool apply_setting(Settings& s,const std::string& key,const std::string& value) {
    if(key=="enabled")return parse_switch(value,s.enabled);
    if(key=="index_pull_trigger")return parse_switch(value,s.indexPullTrigger);
    if(key=="shoulder_wheel")return parse_switch(value,s.shoulderWheel);
    if(key=="left_stick_axis")return parse_axis(value,s.leftStickVertical);
    if(key=="right_stick_axis")return parse_axis(value,s.rightStickVertical);
    if(key=="smoothing_percent")return assign_bounded(value,.01,0,100,s.smoothing);
    if(key=="pinch_activate_mm")return assign_bounded(value,.001,5,60,s.pinchActivateMeters);
    if(key=="pinch_release_mm")return assign_bounded(value,.001,8,90,s.pinchReleaseMeters);
    if(key=="pinch_full_mm")return assign_bounded(value,.001,0,30,s.pinchFullMeters);
    if(key=="pinch_separation_mm")return assign_bounded(value,.001,0,30,s.pinchSeparationMeters);
    if(key=="pinch_cooldown_ms")return assign_bounded(value,.001,0,500,s.pinchCooldownSeconds);
    if(key=="grip_activate_percent")return assign_bounded(value,.01,10,100,s.gripActivate);
    if(key=="grip_release_percent")return assign_bounded(value,.01,0,95,s.gripRelease);
    if(key=="index_pull_fire_percent")return assign_bounded(value,.01,10,100,s.indexPullFire);
    if(key=="index_pull_arm_percent")return assign_bounded(value,.01,0,90,s.indexPullArm);
    if(key=="stick_deadzone_mm")return assign_bounded(value,.001,0,80,s.stickDeadzoneMeters);
    if(key=="stick_range_mm")return assign_bounded(value,.001,20,250,s.stickRangeMeters);
    if(key=="sprint_distance_mm")return assign_bounded(value,.001,0,400,s.sprintDistanceMeters);
    if(key=="click_tap_ms")return assign_bounded(value,.001,50,1000,s.clickTapSeconds);
    if(key=="click_hold_ms")return assign_bounded(value,.001,200,3000,s.clickHoldSeconds);
    if(key=="click_pulse_ms")return assign_bounded(value,.001,20,500,s.clickPulseSeconds);
    if(key=="dual_click_window_ms")return assign_bounded(value,.001,50,1000,s.dualClickWindowSeconds);
    if(key=="dual_click_hold_ms")return assign_bounded(value,.001,0,2000,s.dualClickHoldSeconds);
    if(key=="menu_hold_ms")return assign_bounded(value,.001,0,2000,s.menuHoldSeconds);
    if(key=="palm_facing_percent")return assign_bounded(value,.01,10,100,s.palmFacing);
    if(key=="tracking_grace_ms")return assign_bounded(value,.001,0,500,s.trackingGraceSeconds);
    if(key=="release_ms")return assign_bounded(value,.001,50,2000,s.releaseSeconds);
    if(key=="debounce_ms")return assign_bounded(value,.001,0,200,s.debounceSeconds);
    if(key=="pose_pitch_degrees")return assign_bounded(value,1,-90,90,s.posePitchDegrees);
    if(key=="pose_forward_mm")return assign_bounded(value,.001,-100,100,s.poseForwardMeters);
    if(key=="log_level")return parse_log_level(value,s.logLevel);
    if(key=="log_max_kb")return assign_bounded(value,1,64,65536,s.logMaxKilobytes);
    if(key=="diagnostics")return parse_switch(value,s.diagnostics);
    return false;
}

inline void enforce_ordering(Settings& s) {
    const Settings defaults;
    if(s.pinchReleaseMeters<=s.pinchActivateMeters){
        s.pinchActivateMeters=defaults.pinchActivateMeters;
        s.pinchReleaseMeters=defaults.pinchReleaseMeters;
    }
    if(s.pinchFullMeters>=s.pinchActivateMeters)s.pinchFullMeters=s.pinchActivateMeters*.4;
    if(s.gripRelease>=s.gripActivate){
        s.gripActivate=defaults.gripActivate;
        s.gripRelease=defaults.gripRelease;
    }
    if(s.indexPullArm>=s.indexPullFire){
        s.indexPullFire=defaults.indexPullFire;
        s.indexPullArm=defaults.indexPullArm;
    }
    if(s.clickHoldSeconds<=s.clickTapSeconds)s.clickHoldSeconds=s.clickTapSeconds+.2;
}

inline ParseReport parse_settings(const std::string& text,Settings& s) {
    ParseReport report;
    size_t start=0;
    while(start<=text.size()){
        size_t end=text.find('\n',start);
        if(end==std::string::npos)end=text.size();
        const std::string line=trimmed(text.substr(start,end-start));
        start=end+1;
        if(line.empty()||line[0]==';'||line[0]=='#'||line[0]=='[')continue;
        const size_t equals=line.find('=');
        if(equals==std::string::npos){++report.rejected;continue;}
        const std::string key=lowered(trimmed(line.substr(0,equals)));
        const std::string value=trimmed(line.substr(equals+1));
        if(apply_setting(s,key,value))++report.accepted;
        else ++report.rejected;
    }
    enforce_ordering(s);
    return report;
}

}
