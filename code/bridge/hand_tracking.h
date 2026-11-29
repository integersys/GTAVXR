#pragma once
#include "hand_extensions.h"
#include "hand_input.h"
#include "hand_filter.h"
#include "hands.h"
#include "pose_validation.h"
#include <functional>
#include <string>

namespace native_xr {

class HandTracking {
    PFN_xrCreateHandTrackerEXT createTracker{};
    PFN_xrDestroyHandTrackerEXT destroyTracker{};
    PFN_xrLocateHandJointsEXT locateJoints{};
    PFN_xrGetCurrentInteractionProfile currentProfile{};
    PFN_xrStringToPath stringToPath{};
    XrSession session{};
    XrHandTrackerEXT trackers[2]{};
    XrPath handPaths[2]{};
    XrPath simpleProfile{};
    bool simpleProfileActive[2]={false,false};
    bool profilesStale=true;
    HandExtensions extensions;
    bool ready=false;
    bool restartNoticeLogged=false;
    gx_hands::Settings settings;
    std::wstring settingsPath;
    FILETIME settingsStamp{};
    bool settingsPresent=false;
    uint64_t settingsCheckedTick=0;
    gx_hands::GestureEngine engine;
    gx_hands::PoseFilter gripFilters[2];
    gx_hands::PoseFilter aimFilters[2];
    unsigned overrideMask=0;
    unsigned reportedMask=0;
    uint64_t locateFailures=0;
    LONGLONG qpcFrequency=0;

    double now_seconds()const{
        LARGE_INTEGER counter;QueryPerformanceCounter(&counter);
        return qpcFrequency>0?double(counter.QuadPart)/double(qpcFrequency):0;
    }

    void load_settings(){
        gx_hands::ParseReport report;
        const bool wasEnabled=settings.enabled;
        gx_hands::Settings loaded;
        settingsPresent=read_hand_settings(settingsPath,loaded,report);
        settings=settingsPresent?loaded:gx_hands::Settings();
        log("HAND_SETTINGS present="+std::to_string(settingsPresent?1:0)+" enabled="+std::to_string(settings.enabled?1:0)+
            " accepted="+std::to_string(report.accepted)+" rejected="+std::to_string(report.rejected));
        if(wasEnabled&&!settings.enabled)engine.request_release(now_seconds());
        if(settings.enabled&&!extensions.tracking&&session&&!restartNoticeLogged){
            restartNoticeLogged=true;log("HAND_TRACKING_RESTART_REQUIRED");
        }
    }

    void refresh_settings(){
        const uint64_t tick=GetTickCount64();
        if(tick-settingsCheckedTick<1000)return;
        settingsCheckedTick=tick;
        FILETIME stamp{};
        const bool present=hand_settings_stamp(settingsPath,stamp);
        if(present==settingsPresent&&(!present||CompareFileTime(&stamp,&settingsStamp)==0))return;
        if(present){
            gx_hands::Settings probe;gx_hands::ParseReport report;
            if(!read_hand_settings(settingsPath,probe,report))return;
        }
        settingsStamp=stamp;
        load_settings();
    }

    void refresh_profiles(){
        if(!profilesStale||!currentProfile||!session)return;
        profilesStale=false;
        for(unsigned h=0;h<2;++h){
            XrInteractionProfileState state{XR_TYPE_INTERACTION_PROFILE_STATE};
            simpleProfileActive[h]=XR_SUCCEEDED(currentProfile(session,handPaths[h],&state))&&
                simpleProfile&&state.interactionProfile==simpleProfile;
        }
    }

    bool locate(unsigned hand,XrSpace base,XrTime time,gx_hands::HandSample& sample){
        sample=gx_hands::HandSample();
        if(!ready||!trackers[hand]||!base||time<=0)return false;
        XrHandJointLocationEXT joints[XR_HAND_JOINT_COUNT_EXT]{};
        XrHandJointLocationsEXT locations{XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
        locations.jointCount=XR_HAND_JOINT_COUNT_EXT;locations.jointLocations=joints;
        XrHandTrackingDataSourceStateEXT source{XR_TYPE_HAND_TRACKING_DATA_SOURCE_STATE_EXT};
        if(extensions.dataSource)locations.next=&source;
        XrHandJointsLocateInfoEXT info{XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
        info.baseSpace=base;info.time=time;
        const XrResult result=locateJoints(trackers[hand],&info,&locations);
        if(XR_FAILED(result)){
            if(++locateFailures==1||locateFailures%600==0)log("HAND_LOCATE_FAILED hand="+std::to_string(hand)+" result="+std::to_string(int(result)));
            return false;
        }
        const bool optical=!extensions.dataSource||(source.isActive&&source.dataSource==XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT);
        sample.active=locations.isActive&&optical;
        if(!sample.active)return false;
        constexpr XrSpaceLocationFlags valid=XR_SPACE_LOCATION_POSITION_VALID_BIT|XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        for(unsigned j=0;j<gx_hands::JOINT_COUNT;++j){
            const XrHandJointLocationEXT& in=joints[j];
            gx_hands::Joint& out=sample.joints[j];
            out.position=gx_hands::vec(in.pose.position.x,in.pose.position.y,in.pose.position.z);
            out.orientation=gx_hands::quat(in.pose.orientation.x,in.pose.orientation.y,in.pose.orientation.z,in.pose.orientation.w);
            out.radius=in.radius;
            out.valid=(in.locationFlags&valid)==valid;
            out.tracked=(in.locationFlags&XR_SPACE_LOCATION_POSITION_TRACKED_BIT)!=0;
        }
        return true;
    }

    void destroy_trackers(){
        for(auto& t:trackers)if(t){if(destroyTracker)destroyTracker(t);t=XR_NULL_HANDLE;}
    }

    XrResult create_trackers(bool optical){
        XrHandTrackingDataSourceEXT unobstructed=XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT;
        XrHandTrackingDataSourceInfoEXT source{XR_TYPE_HAND_TRACKING_DATA_SOURCE_INFO_EXT};
        source.requestedDataSourceCount=1;source.requestedDataSources=&unobstructed;
        for(unsigned h=0;h<2;++h){
            XrHandTrackerCreateInfoEXT create{XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
            create.hand=h?XR_HAND_RIGHT_EXT:XR_HAND_LEFT_EXT;create.handJointSet=XR_HAND_JOINT_SET_DEFAULT_EXT;
            if(optical)create.next=&source;
            const XrResult result=createTracker(session,&create,&trackers[h]);
            if(XR_FAILED(result)){destroy_trackers();return result;}
        }
        return XR_SUCCESS;
    }

    bool claims(unsigned hand,bool featuresValid,uint32_t controllerMask)const{
        if(!ready||!settings.enabled||!featuresValid)return false;
        const bool controllerActive=(controllerMask&(1u<<hand))!=0;
        return extensions.dataSource||!controllerActive||simpleProfileActive[hand];
    }

    void report_sources(){
        if(overrideMask==reportedMask)return;
        for(unsigned h=0;h<2;++h)if((overrideMask^reportedMask)&(1u<<h))
            log("HAND_INPUT hand="+std::to_string(h)+" source="+((overrideMask&(1u<<h))?"hands":"controller"));
        reportedMask=overrideMask;
    }

    gx_hands::PoseOptions pose_options()const{
        gx_hands::PoseOptions o;o.pitchDegrees=settings.posePitchDegrees;o.forwardMeters=settings.poseForwardMeters;
        return o;
    }

public:
    std::function<void(const std::string&)> log=[](const std::string&){};

    void configure(const std::function<void(const std::string&)>& logger){
        log=logger;
        LARGE_INTEGER frequency;QueryPerformanceFrequency(&frequency);qpcFrequency=frequency.QuadPart;
        settingsPath=hand_settings_path();
        hand_settings_stamp(settingsPath,settingsStamp);
        settingsCheckedTick=GetTickCount64();
        load_settings();
    }

    bool wanted()const{return settings.enabled;}

    void initialize(PFN_xrGetInstanceProcAddr get,XrInstance instance,XrSystemId system,XrSession s,
                    const HandExtensions& enabled,PFN_xrGetSystemProperties systemProperties){
        extensions=enabled;
        if(!extensions.tracking){
            if(settings.enabled)log("HAND_TRACKING_UNAVAILABLE reason=extension");
            return;
        }
        XrSystemHandTrackingPropertiesEXT handProperties{XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT};
        XrSystemProperties properties{XR_TYPE_SYSTEM_PROPERTIES};properties.next=&handProperties;
        if(!systemProperties||XR_FAILED(systemProperties(instance,system,&properties))||!handProperties.supportsHandTracking){
            log("HAND_TRACKING_UNAVAILABLE reason=system");return;
        }
        const bool loaded=
            XR_SUCCEEDED(get(instance,"xrCreateHandTrackerEXT",reinterpret_cast<PFN_xrVoidFunction*>(&createTracker)))&&createTracker&&
            XR_SUCCEEDED(get(instance,"xrDestroyHandTrackerEXT",reinterpret_cast<PFN_xrVoidFunction*>(&destroyTracker)))&&destroyTracker&&
            XR_SUCCEEDED(get(instance,"xrLocateHandJointsEXT",reinterpret_cast<PFN_xrVoidFunction*>(&locateJoints)))&&locateJoints&&
            XR_SUCCEEDED(get(instance,"xrStringToPath",reinterpret_cast<PFN_xrVoidFunction*>(&stringToPath)))&&stringToPath;
        if(!loaded){log("HAND_TRACKING_UNAVAILABLE reason=entry_points");return;}
        if(XR_FAILED(get(instance,"xrGetCurrentInteractionProfile",reinterpret_cast<PFN_xrVoidFunction*>(&currentProfile))))currentProfile=nullptr;
        session=s;
        XrResult result=create_trackers(extensions.dataSource);
        if(XR_FAILED(result)&&extensions.dataSource){
            log("HAND_TRACKING_DATA_SOURCE_REJECTED result="+std::to_string(int(result)));
            extensions.dataSource=false;
            result=create_trackers(false);
        }
        if(XR_FAILED(result)){
            log("HAND_TRACKING_UNAVAILABLE reason=tracker result="+std::to_string(int(result)));
            close();return;
        }
        if(XR_FAILED(stringToPath(instance,"/user/hand/left",&handPaths[0]))||
           XR_FAILED(stringToPath(instance,"/user/hand/right",&handPaths[1]))||
           XR_FAILED(stringToPath(instance,"/interaction_profiles/khr/simple_controller",&simpleProfile)))currentProfile=nullptr;
        ready=true;profilesStale=true;
        log(std::string("HAND_TRACKING_READY data_source=")+(extensions.dataSource?"1":"0")+" enabled="+(settings.enabled?"1":"0"));
    }

    void profiles_changed(){profilesStale=true;}

    void apply_input(GxInput& out,XrSpace base,XrTime time,bool live,bool inVehicle,bool inMenu=false){
        refresh_settings();
        if(!ready||(!settings.enabled&&!overrideMask))return;
        refresh_profiles();
        const uint32_t controllerMask=out.active_hands;
        gx_hands::HandFeatures features[2];
        bool allowed[2]={false,false};
        for(unsigned h=0;h<2;++h){
            gx_hands::HandSample sample;
            if(live&&locate(h,base,time,sample))features[h]=gx_hands::extract_features(sample);
            allowed[h]=claims(h,features[h].valid,controllerMask)||!features[h].valid;
            if(!settings.enabled)allowed[h]=false;
        }
        gx_hands::Context context;
        context.seconds=now_seconds();
        context.head=gx_hands::head_reference(out.head,live&&out.head_valid);
        context.inVehicle=inVehicle;
        context.inMenu=inMenu;
        engine.update(features,context,settings,allowed);
        gx_hands::ControllerState states[2];
        unsigned mask=0;
        for(unsigned h=0;h<2;++h){
            states[h]=engine.state(h);
            const bool controllerActive=(controllerMask&(1u<<h))!=0;
            const bool controllerWins=controllerActive&&!simpleProfileActive[h]&&!claims(h,features[h].valid,controllerMask);
            if(engine.phase(h)!=gx_hands::LOST&&!controllerWins)mask|=1u<<h;
        }
        overrideMask=mask;
        gx_hands::merge(out,states,overrideMask);
        report_sources();
    }

    unsigned override_mask()const{return overrideMask;}

    bool hand_pose(unsigned hand,XrSpace base,XrTime time,bool aim,GxPose& pose){
        pose=GxPose{};
        if(hand>=2||!(overrideMask&(1u<<hand)))return false;
        gx_hands::PoseFilter& filter=aim?aimFilters[hand]:gripFilters[hand];
        gx_hands::HandSample sample;
        if(!locate(hand,base,time,sample)||!gx_hands::usable(sample)){filter.reset();return false;}
        const gx_hands::PoseOptions options=pose_options();
        GxPose raw=aim?gx_hands::aim_pose(sample,hand,options):gx_hands::grip_pose(sample,hand,options);
        raw=filter.apply(raw,double(time)*1e-9,gx_hands::tuning_for(settings.smoothing));
        if(gx_pose::validate(raw)==gx_pose::Rejected){filter.reset();return false;}
        pose=raw;
        return true;
    }

    void apply_poses(GxHandTargets& out,XrSpace base,XrTime time,bool aim){
        if(!overrideMask)return;
        for(unsigned h=0;h<2;++h){
            if(!(overrideMask&(1u<<h)))continue;
            out.valid_mask&=~(1u<<h);
            if(hand_pose(h,base,time,aim,out.local[h]))out.valid_mask|=1u<<h;
        }
    }

    void close(){
        destroy_trackers();
        ready=false;session=XR_NULL_HANDLE;overrideMask=0;reportedMask=0;
        for(auto& f:gripFilters)f.reset();
        for(auto& f:aimFilters)f.reset();
        engine=gx_hands::GestureEngine();
    }
};

}
