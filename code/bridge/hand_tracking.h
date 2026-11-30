#pragma once
#include "hand_extensions.h"
#include "hand_diag_channel.h"
#include "hand_filter.h"
#include "hand_xr_text.h"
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
    gx_hands::EventLog ownLog;
    gx_hands::EventLog* events=&ownLog;
    std::wstring settingsPath;
    FILETIME settingsStamp{};
    bool settingsPresent=false;
    uint64_t settingsCheckedTick=0;
    gx_hands::HandPipeline pipeline;
    gx_hands::PoseFilter gripFilters[2];
    gx_hands::PoseFilter aimFilters[2];
    gx_hands::LogThrottle locateThrottle[2];
    gx_hands::RuntimeStatus runtime;
    gx_diag::Recorder recorder;
    gx_diag::DeliveredPoses delivered;
    uint32_t diagnosticSource=gx_diag::SOURCE_BRIDGE;
    gx_diag::ChannelWriter channel;
    gx_diag::ChannelName channelName=gx_diag::default_channel_name();
    uint64_t channelRetryAt=0;
    bool viewerConnected=false;
    bool channelBusyLogged=false;
    bool settingsLoaded=false;
    LONGLONG qpcFrequency=0;

    double now_seconds()const{
        LARGE_INTEGER counter;QueryPerformanceCounter(&counter);
        return qpcFrequency>0?double(counter.QuadPart)/double(qpcFrequency):0;
    }

    void load_settings(){
        gx_hands::ParseReport report;
        gx_hands::Settings loaded;
        settingsPresent=read_hand_settings(settingsPath,loaded,report);
        settings=settingsPresent?loaded:gx_hands::Settings();
        runtime.settingsPresent=settingsPresent;
        pipeline.set_settings(settings,now_seconds());
        events->write(report.rejected?gx_hands::LOG_WARNING:gx_hands::LOG_INFO,-1,"HAND_SETTINGS",
            "present="+std::to_string(settingsPresent?1:0)+" enabled="+std::to_string(settings.enabled?1:0)+
            " accepted="+std::to_string(report.accepted)+" rejected="+std::to_string(report.rejected)+
            " log_level="+gx_hands::level_name(settings.logLevel)+" diagnostics="+(settings.diagnostics?"1":"0")+
            (settingsLoaded?" reload=1":""));
        settingsLoaded=true;
        if(settings.enabled&&!extensions.tracking&&session&&!restartNoticeLogged){
            restartNoticeLogged=true;events->write(gx_hands::LOG_WARNING,-1,"HAND_TRACKING_RESTART_REQUIRED");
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
            unsigned suppressed=0;
            if(locateThrottle[hand].allow(now_seconds(),1,10.0,suppressed))
                events->write(gx_hands::LOG_WARNING,int(hand),"HAND_LOCATE_FAILED",gx_hands::xr_result_text(result)+
                              (suppressed?" suppressed="+std::to_string(suppressed):""));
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
            if(XR_FAILED(result)){
                events->write(gx_hands::LOG_WARNING,int(h),"HAND_TRACKER_CREATE_FAILED",
                              std::string("data_source=")+(optical?"1 ":"0 ")+gx_hands::xr_result_text(result));
                destroy_trackers();
                return result;
            }
            events->write(gx_hands::LOG_DEBUG,int(h),"HAND_TRACKER_CREATED",std::string("data_source=")+(optical?"1":"0"));
        }
        return XR_SUCCESS;
    }

    template<class F> bool resolve(PFN_xrGetInstanceProcAddr get,XrInstance instance,const char* name,F& target,bool required){
        PFN_xrVoidFunction raw=nullptr;
        const XrResult result=get?get(instance,name,&raw):XR_ERROR_FUNCTION_UNSUPPORTED;
        if(XR_SUCCEEDED(result)&&raw){target=reinterpret_cast<F>(raw);return true;}
        target=nullptr;
        events->write(required?gx_hands::LOG_ERROR:gx_hands::LOG_WARNING,-1,"HAND_FUNCTION_MISSING",
                      std::string("name=")+name+" "+gx_hands::xr_result_text(XR_FAILED(result)?result:XR_ERROR_FUNCTION_UNSUPPORTED));
        return false;
    }

    void unavailable(gx_hands::TrackerStatus status,gx_hands::LogLevel level,const std::string& details){
        runtime.tracker=status;
        events->write(level,-1,"HAND_TRACKING_UNAVAILABLE",details);
    }

    gx_hands::PoseOptions pose_options()const{
        gx_hands::PoseOptions o;o.pitchDegrees=settings.posePitchDegrees;o.forwardMeters=settings.poseForwardMeters;
        return o;
    }

    void set_viewer(bool connected){
        if(connected==viewerConnected)return;
        viewerConnected=connected;
        events->set_observer_level(connected?gx_hands::LOG_DEBUG:gx_hands::LOG_INFO);
        if(connected)events->write(gx_hands::LOG_INFO,-1,"VISUALIZER_CONNECTED","pid="+std::to_string(channel.reader_pid()));
        else events->write(gx_hands::LOG_INFO,-1,"VISUALIZER_DISCONNECTED");
    }

    void close_channel(){
        if(channel.is_open())channel.close();
        set_viewer(false);
        channelBusyLogged=false;
    }

    void publish_diagnostics(){
        if(!settings.diagnostics||!settingsPresent){close_channel();return;}
        const uint64_t now=gx_diag::channel_micros();
        if(!channel.is_open()){
            if(now<channelRetryAt)return;
            channelRetryAt=now+5000000;
            if(!channel.open(channelName)){
                events->write(gx_hands::LOG_WARNING,-1,"DIAGNOSTICS_CHANNEL_FAILED","error="+std::to_string(GetLastError())+" retry_s=5");
                return;
            }
            events->write(gx_hands::LOG_INFO,-1,"DIAGNOSTICS_CHANNEL_OPEN","name=\""+utf8(channelName)+"\"");
        }
        channel.heartbeat(now);
        if(!channel.owns()){
            if(!channelBusyLogged){channelBusyLogged=true;events->write(gx_hands::LOG_DEBUG,-1,"DIAGNOSTICS_CHANNEL_BUSY","another producer owns it");}
            set_viewer(false);
            return;
        }
        channelBusyLogged=false;
        set_viewer(channel.reader_present(now));
        if(viewerConnected)channel.publish(recorder.frame(),now);
    }

    void record(const gx_hands::FrameInput* frame,bool live,double seconds){
        recorder.capture(pipeline,runtime,frame,diagnosticSource,live,delivered,seconds);
        recorder.log_state(*events,seconds);
        publish_diagnostics();
    }

    void start(){
        pipeline.set_log(*events);
        events->set_observer(recorder.observer());
        events->set_observer_level(gx_hands::LOG_INFO);
        LARGE_INTEGER frequency;QueryPerformanceFrequency(&frequency);qpcFrequency=frequency.QuadPart;
        settingsPath=hand_settings_path();
        events->write(gx_hands::LOG_INFO,-1,"HAND_SETTINGS_FILE","path=\""+utf8(settingsPath)+"\"");
        hand_settings_stamp(settingsPath,settingsStamp);
        settingsCheckedTick=GetTickCount64();
        load_settings();
    }

public:
    void configure(const std::function<void(const std::string&)>& logger){
        ownLog.set_sink([logger](gx_hands::LogLevel,const std::string& line){logger(line);});
        events=&ownLog;
        start();
    }

    void configure(gx_hands::EventLog& shared){
        events=&shared;
        start();
    }

    gx_hands::EventLog& event_log(){return *events;}
    const gx_hands::HandPipeline& state()const{return pipeline;}
    const gx_hands::RuntimeStatus& runtime_status()const{return runtime;}
    const gx_diag::Frame& diagnostics()const{return recorder.frame();}
    void set_diagnostic_source(uint32_t source){diagnosticSource=source;}
    void set_diagnostic_channel(const gx_diag::ChannelName& name){close_channel();channelName=name;channelRetryAt=0;}
    bool visualizer_connected()const{return viewerConnected;}

    HandTracking()=default;
    HandTracking(const HandTracking&)=delete;
    HandTracking& operator=(const HandTracking&)=delete;
    ~HandTracking(){channel.close();events->set_observer(nullptr);}

    void set_runtime(const std::string& name,uint64_t version){
        runtime.runtimeName=name;
        runtime.runtimeVersion=version;
    }

    void session_state(XrSessionState state){
        const XrSessionState before=XrSessionState(runtime.sessionState);
        if(state==before)return;
        runtime.sessionState=int(state);
        events->write(gx_hands::LOG_INFO,-1,"SESSION_STATE",std::string("from=")+gx_hands::xr_session_state_name(before)+
                      " to="+gx_hands::xr_session_state_name(state));
        if(state==XR_SESSION_STATE_FOCUSED)events->write(gx_hands::LOG_INFO,-1,"SESSION_FOCUS","gained");
        else if(before==XR_SESSION_STATE_FOCUSED)events->write(gx_hands::LOG_INFO,-1,"SESSION_FOCUS","lost hand input pauses");
    }

    bool wanted()const{return settings.enabled;}

    void initialize(PFN_xrGetInstanceProcAddr get,XrInstance instance,XrSystemId system,XrSession s,
                    const HandExtensions& enabled,PFN_xrGetSystemProperties systemProperties){
        extensions=enabled;
        runtime.trackingOffered=enabled.trackingOffered||enabled.tracking;
        runtime.trackingEnabled=enabled.tracking;
        runtime.dataSourceOffered=enabled.dataSourceOffered||enabled.dataSource;
        runtime.dataSourceEnabled=enabled.dataSource;
        if(!extensions.tracking){
            unavailable(gx_hands::TRACKER_NO_EXTENSION,settings.enabled?gx_hands::LOG_WARNING:gx_hands::LOG_INFO,
                        std::string("reason=extension offered=")+(runtime.trackingOffered?"1":"0"));
            return;
        }
        XrSystemHandTrackingPropertiesEXT handProperties{XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT};
        XrSystemProperties properties{XR_TYPE_SYSTEM_PROPERTIES};properties.next=&handProperties;
        const XrResult propertiesResult=systemProperties?systemProperties(instance,system,&properties):XR_ERROR_FUNCTION_UNSUPPORTED;
        if(XR_FAILED(propertiesResult)){
            unavailable(gx_hands::TRACKER_NO_SYSTEM_SUPPORT,gx_hands::LOG_WARNING,"reason=system "+gx_hands::xr_result_text(propertiesResult));
            return;
        }
        runtime.systemSupports=handProperties.supportsHandTracking!=0;
        events->write(gx_hands::LOG_INFO,-1,"HAND_TRACKING_SYSTEM",std::string("name=\"")+properties.systemName+"\" vendor="+
                      std::to_string(properties.vendorId)+" supports_hand_tracking="+(runtime.systemSupports?"1":"0"));
        if(!runtime.systemSupports){
            unavailable(gx_hands::TRACKER_NO_SYSTEM_SUPPORT,gx_hands::LOG_WARNING,"reason=system supports_hand_tracking=0");
            return;
        }
        const bool loaded=resolve(get,instance,"xrCreateHandTrackerEXT",createTracker,true)&&
            resolve(get,instance,"xrDestroyHandTrackerEXT",destroyTracker,true)&&
            resolve(get,instance,"xrLocateHandJointsEXT",locateJoints,true)&&
            resolve(get,instance,"xrStringToPath",stringToPath,true);
        if(!loaded){unavailable(gx_hands::TRACKER_ENTRY_POINTS,gx_hands::LOG_ERROR,"reason=entry_points");return;}
        resolve(get,instance,"xrGetCurrentInteractionProfile",currentProfile,false);
        session=s;
        XrResult result=create_trackers(extensions.dataSource);
        if(XR_FAILED(result)&&extensions.dataSource){
            events->write(gx_hands::LOG_WARNING,-1,"HAND_TRACKING_DATA_SOURCE_REJECTED",gx_hands::xr_result_text(result)+" retry=without_data_source");
            extensions.dataSource=false;
            runtime.dataSourceEnabled=false;
            result=create_trackers(false);
        }
        if(XR_FAILED(result)){
            close();
            runtime.trackerResult=int(result);
            unavailable(gx_hands::TRACKER_CREATE_FAILED,gx_hands::LOG_ERROR,"reason=tracker "+gx_hands::xr_result_text(result));
            return;
        }
        if(XR_FAILED(stringToPath(instance,"/user/hand/left",&handPaths[0]))||
           XR_FAILED(stringToPath(instance,"/user/hand/right",&handPaths[1]))||
           XR_FAILED(stringToPath(instance,"/interaction_profiles/khr/simple_controller",&simpleProfile))){
            currentProfile=nullptr;
            events->write(gx_hands::LOG_WARNING,-1,"HAND_PROFILE_PATHS_FAILED","simple_controller_detection=0");
        }
        ready=true;profilesStale=true;
        runtime.tracker=gx_hands::TRACKER_READY;
        runtime.trackerResult=0;
        events->write(gx_hands::LOG_INFO,-1,"HAND_TRACKING_READY",std::string("data_source=")+(extensions.dataSource?"1":"0")+
                      " enabled="+(settings.enabled?"1":"0"));
    }

    void profiles_changed(){profilesStale=true;}

    void apply_input(GxInput& out,XrSpace base,XrTime time,bool live,bool inVehicle,bool inMenu=false){
        refresh_settings();
        if(!ready||(!settings.enabled&&!pipeline.override_mask())){
            const double seconds=now_seconds();
            pipeline.idle(out,seconds);
            record(nullptr,live,seconds);
            return;
        }
        refresh_profiles();
        gx_hands::FrameInput frame;
        frame.seconds=now_seconds();
        frame.live=live;
        frame.inVehicle=inVehicle;
        frame.inMenu=inMenu;
        frame.dataSource=extensions.dataSource;
        for(unsigned h=0;h<2;++h){
            frame.simpleProfile[h]=simpleProfileActive[h];
            frame.located[h]=live&&locate(h,base,time,frame.samples[h]);
        }
        pipeline.process(out,frame);
        record(&frame,live,frame.seconds);
    }

    unsigned override_mask()const{return pipeline.override_mask();}

    bool hand_pose(unsigned hand,XrSpace base,XrTime time,bool aim,GxPose& pose){
        pose=GxPose{};
        if(hand>=2)return false;
        bool& validFlag=aim?delivered.aimValid[hand]:delivered.gripValid[hand];
        validFlag=false;
        if(!(pipeline.override_mask()&(1u<<hand)))return false;
        gx_hands::PoseFilter& filter=aim?aimFilters[hand]:gripFilters[hand];
        gx_hands::HandSample sample;
        if(!locate(hand,base,time,sample)||!gx_hands::usable(sample)){filter.reset();return false;}
        const gx_hands::PoseOptions options=pose_options();
        GxPose raw=aim?gx_hands::aim_pose(sample,hand,options):gx_hands::grip_pose(sample,hand,options);
        raw=filter.apply(raw,double(time)*1e-9,gx_hands::tuning_for(settings.smoothing));
        if(gx_pose::validate(raw)==gx_pose::Rejected){filter.reset();return false;}
        pose=raw;
        (aim?delivered.aim[hand]:delivered.grip[hand])=raw;
        validFlag=true;
        return true;
    }

    void apply_poses(GxHandTargets& out,XrSpace base,XrTime time,bool aim){
        const unsigned overrideMask=pipeline.override_mask();
        if(!overrideMask)return;
        for(unsigned h=0;h<2;++h){
            if(!(overrideMask&(1u<<h)))continue;
            out.valid_mask&=~(1u<<h);
            if(hand_pose(h,base,time,aim,out.local[h]))out.valid_mask|=1u<<h;
        }
    }

    void close(){
        const bool hadTrackers=trackers[0]||trackers[1];
        destroy_trackers();
        if(hadTrackers){
            events->write(gx_hands::LOG_INFO,-1,"HAND_TRACKERS_DESTROYED");
            runtime.tracker=gx_hands::TRACKER_CLOSED;
        }
        ready=false;session=XR_NULL_HANDLE;
        delivered=gx_diag::DeliveredPoses();
        close_channel();
        for(auto& f:gripFilters)f.reset();
        for(auto& f:aimFilters)f.reset();
        pipeline.reset();
    }
};

}
