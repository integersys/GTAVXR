#include <windows.h>
#include "../hand_tracking.h"
#include "../hand_synthetic.h"
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

using namespace gx_synthetic;

namespace {

int failures=0;
int checks=0;

void check(bool condition,const char* expression,int line){
    ++checks;
    if(condition)return;
    ++failures;
    std::printf("FAILED line %d: %s\n",line,expression);
}

#define CHECK(x) check((x),#x,__LINE__)

struct MockRuntime {
    std::vector<std::string> extensions;
    bool supportsHandTracking=true;
    bool failTrackerCreation=false;
    bool rejectDataSource=false;
    bool failLocate=false;
    bool chainedUnobstructed[2]={false,false};
    int trackersCreated=0;
    int trackersDestroyed=0;
    bool handActive[2]={true,true};
    XrHandTrackingDataSourceEXT dataSource[2]={XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT,XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT};
    gx_hands::Vec3 position[2]={gx_hands::vec(-.2,1.1,-.35),gx_hands::vec(.2,1.1,-.35)};
    HandShape shape[2];
    XrPath currentProfile[2]={XR_NULL_PATH,XR_NULL_PATH};
    std::vector<std::string> paths;
};

MockRuntime runtime;

XrResult XRAPI_CALL enumerate_extensions(const char*,uint32_t capacity,uint32_t* count,XrExtensionProperties* out){
    *count=uint32_t(runtime.extensions.size());
    if(!capacity)return XR_SUCCESS;
    if(capacity<*count)return XR_ERROR_SIZE_INSUFFICIENT;
    for(uint32_t i=0;i<*count;++i){
        std::memset(out[i].extensionName,0,sizeof(out[i].extensionName));
        std::strncpy(out[i].extensionName,runtime.extensions[i].c_str(),sizeof(out[i].extensionName)-1);
        out[i].extensionVersion=1;
    }
    return XR_SUCCESS;
}

XrResult XRAPI_CALL system_properties(XrInstance,XrSystemId,XrSystemProperties* properties){
    for(auto* next=reinterpret_cast<XrBaseOutStructure*>(properties->next);next;next=next->next)
        if(next->type==XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT)
            reinterpret_cast<XrSystemHandTrackingPropertiesEXT*>(next)->supportsHandTracking=runtime.supportsHandTracking;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL create_tracker(XrSession,const XrHandTrackerCreateInfoEXT* info,XrHandTrackerEXT* out){
    if(runtime.failTrackerCreation&&info->hand==XR_HAND_RIGHT_EXT)return XR_ERROR_FEATURE_UNSUPPORTED;
    const unsigned hand=info->hand==XR_HAND_RIGHT_EXT?1:0;
    if(runtime.rejectDataSource&&info->next)return XR_ERROR_VALIDATION_FAILURE;
    for(auto* next=reinterpret_cast<const XrBaseInStructure*>(info->next);next;next=next->next)
        if(next->type==XR_TYPE_HAND_TRACKING_DATA_SOURCE_INFO_EXT){
            const auto* source=reinterpret_cast<const XrHandTrackingDataSourceInfoEXT*>(next);
            runtime.chainedUnobstructed[hand]=source->requestedDataSourceCount==1&&
                source->requestedDataSources[0]==XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT;
        }
    ++runtime.trackersCreated;
    *out=reinterpret_cast<XrHandTrackerEXT>(uintptr_t(0x100+hand));
    return XR_SUCCESS;
}

XrResult XRAPI_CALL destroy_tracker(XrHandTrackerEXT){++runtime.trackersDestroyed;return XR_SUCCESS;}

XrResult XRAPI_CALL locate_joints(XrHandTrackerEXT tracker,const XrHandJointsLocateInfoEXT*,XrHandJointLocationsEXT* locations){
    if(runtime.failLocate)return XR_ERROR_RUNTIME_FAILURE;
    const unsigned hand=unsigned(reinterpret_cast<uintptr_t>(tracker)-0x100);
    for(auto* next=reinterpret_cast<XrBaseOutStructure*>(locations->next);next;next=next->next)
        if(next->type==XR_TYPE_HAND_TRACKING_DATA_SOURCE_STATE_EXT){
            auto* state=reinterpret_cast<XrHandTrackingDataSourceStateEXT*>(next);
            state->isActive=runtime.handActive[hand];state->dataSource=runtime.dataSource[hand];
        }
    locations->isActive=runtime.handActive[hand];
    if(!runtime.handActive[hand]){
        for(uint32_t j=0;j<locations->jointCount;++j)locations->jointLocations[j].locationFlags=0;
        return XR_SUCCESS;
    }
    const gx_hands::HandSample sample=make_hand(hand,runtime.position[hand],gx_hands::Quat(),runtime.shape[hand]);
    for(uint32_t j=0;j<locations->jointCount&&j<gx_hands::JOINT_COUNT;++j){
        XrHandJointLocationEXT& out=locations->jointLocations[j];
        const gx_hands::Joint& in=sample.joints[j];
        out.locationFlags=XR_SPACE_LOCATION_POSITION_VALID_BIT|XR_SPACE_LOCATION_ORIENTATION_VALID_BIT|
            XR_SPACE_LOCATION_POSITION_TRACKED_BIT|XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
        out.pose.position={float(in.position.x),float(in.position.y),float(in.position.z)};
        out.pose.orientation={float(in.orientation.x),float(in.orientation.y),float(in.orientation.z),float(in.orientation.w)};
        out.radius=float(in.radius);
    }
    return XR_SUCCESS;
}

XrResult XRAPI_CALL string_to_path(XrInstance,const char* text,XrPath* out){
    for(size_t i=0;i<runtime.paths.size();++i)if(runtime.paths[i]==text){*out=XrPath(i+1);return XR_SUCCESS;}
    runtime.paths.push_back(text);*out=XrPath(runtime.paths.size());
    return XR_SUCCESS;
}

XrPath path_of(const char* text){XrPath p=0;string_to_path(XR_NULL_HANDLE,text,&p);return p;}

XrResult XRAPI_CALL current_profile(XrSession,XrPath user,XrInteractionProfileState* state){
    state->interactionProfile=XR_NULL_PATH;
    if(user==path_of("/user/hand/left"))state->interactionProfile=runtime.currentProfile[0];
    if(user==path_of("/user/hand/right"))state->interactionProfile=runtime.currentProfile[1];
    return XR_SUCCESS;
}

XrResult XRAPI_CALL get_proc(XrInstance,const char* name,PFN_xrVoidFunction* out){
    const std::string n(name);
    *out=nullptr;
    if(n=="xrCreateHandTrackerEXT")*out=reinterpret_cast<PFN_xrVoidFunction>(&create_tracker);
    else if(n=="xrDestroyHandTrackerEXT")*out=reinterpret_cast<PFN_xrVoidFunction>(&destroy_tracker);
    else if(n=="xrLocateHandJointsEXT")*out=reinterpret_cast<PFN_xrVoidFunction>(&locate_joints);
    else if(n=="xrStringToPath")*out=reinterpret_cast<PFN_xrVoidFunction>(&string_to_path);
    else if(n=="xrGetCurrentInteractionProfile")*out=reinterpret_cast<PFN_xrVoidFunction>(&current_profile);
    return *out?XR_SUCCESS:XR_ERROR_FUNCTION_UNSUPPORTED;
}

std::wstring settingsDirectory;

void write_settings(const std::string& text){
    const std::wstring path=settingsDirectory+L"hand-tracking.ini";
    const HANDLE file=CreateFileW(path.c_str(),GENERIC_WRITE,0,nullptr,CREATE_ALWAYS,FILE_ATTRIBUTE_NORMAL,nullptr);
    DWORD written=0;WriteFile(file,text.data(),DWORD(text.size()),&written,nullptr);CloseHandle(file);
}

void remove_settings(){DeleteFileW((settingsDirectory+L"hand-tracking.ini").c_str());}

struct Harness {
    native_xr::HandTracking tracking;
    std::vector<std::string> lines;
    XrSpace space=reinterpret_cast<XrSpace>(uintptr_t(0x55));

    explicit Harness(bool dataSource){
        tracking.configure([this](const std::string& s){lines.push_back(s);});
        native_xr::HandExtensions extensions;extensions.tracking=true;extensions.dataSource=dataSource;
        tracking.initialize(&get_proc,reinterpret_cast<XrInstance>(uintptr_t(1)),XrSystemId(1),
                            reinterpret_cast<XrSession>(uintptr_t(2)),extensions,&system_properties);
    }

    bool logged(const std::string& prefix)const{
        for(const auto& l:lines)if(l.find(prefix)!=std::string::npos)return true;
        return false;
    }

    GxInput controller_input(uint32_t activeHands)const{
        GxInput in{};in.size=sizeof(in);in.version=1;in.active_hands=activeHands;in.head_valid=1;in.head.y=1.6;in.head.qw=1;
        if(activeHands&2){in.trigger[1]=.2f;in.buttons|=GX_B;}
        if(activeHands&1){in.stick[0][1]=.4f;}
        return in;
    }

    GxInput read(uint32_t activeHands,bool live=true){
        GxInput in=controller_input(activeHands);
        tracking.apply_input(in,space,XrTime(1000000000),live,false);
        return in;
    }

    GxInput read_for(uint32_t activeHands,DWORD milliseconds){
        GxInput last{};
        const ULONGLONG end=GetTickCount64()+milliseconds;
        do{last=read(activeHands);Sleep(5);}while(GetTickCount64()<end);
        return last;
    }
};

void reset_runtime(){
    runtime=MockRuntime();
    for(auto& s:runtime.shape)s=open_hand();
}

void test_extension_selection(){
    reset_runtime();
    std::vector<const char*> names{"XR_KHR_D3D11_enable"};
    native_xr::HandExtensions chosen=native_xr::choose_hand_extensions(&enumerate_extensions,true,names);
    CHECK(!chosen.tracking&&names.size()==1);
    runtime.extensions={"XR_KHR_D3D11_enable","XR_EXT_hand_tracking"};
    chosen=native_xr::choose_hand_extensions(&enumerate_extensions,true,names);
    CHECK(chosen.tracking&&!chosen.dataSource&&names.size()==2);
    names.resize(1);
    runtime.extensions.push_back("XR_EXT_hand_tracking_data_source");
    chosen=native_xr::choose_hand_extensions(&enumerate_extensions,true,names);
    CHECK(chosen.tracking&&chosen.dataSource&&names.size()==3);
    names.resize(1);
    chosen=native_xr::choose_hand_extensions(&enumerate_extensions,false,names);
    CHECK(!chosen.tracking&&names.size()==1);
    chosen=native_xr::choose_hand_extensions(nullptr,true,names);
    CHECK(!chosen.tracking&&names.size()==1);
}

void test_settings_path_defaults_to_bridge_folder(){
    const std::wstring configured=native_xr::hand_settings_path();
    CHECK(configured==settingsDirectory+L"hand-tracking.ini");
    SetEnvironmentVariableW(L"GTAVXR_HAND_TRACKING_SETTINGS",nullptr);
    wchar_t module[MAX_PATH]={};
    GetModuleFileNameW(nullptr,module,MAX_PATH);
    std::wstring expected(module);
    expected=expected.substr(0,expected.find_last_of(L"/\\")+1)+L"hand-tracking.ini";
    CHECK(native_xr::hand_settings_path()==expected);
    SetEnvironmentVariableW(L"GTAVXR_HAND_TRACKING_SETTINGS",configured.c_str());
}

void test_settings_file_controls_request(){
    remove_settings();
    CHECK(!native_xr::hand_tracking_requested());
    write_settings("enabled=1\n");
    CHECK(native_xr::hand_tracking_requested());
    write_settings("enabled=0\n");
    CHECK(!native_xr::hand_tracking_requested());
}

void test_disabled_mode_leaves_input_untouched(){
    reset_runtime();write_settings("enabled=0\n");
    Harness h(true);
    runtime.shape[1]=pinch(gx_hands::INDEX);
    const GxInput expected=h.controller_input(0);
    GxInput in=h.read_for(0,100);
    CHECK(std::memcmp(&in,&expected,sizeof(in))==0);
    const GxInput controllers=h.controller_input(3);
    in=h.read(3);
    CHECK(std::memcmp(&in,&controllers,sizeof(in))==0);
}

void test_trackers_request_optical_data(){
    reset_runtime();write_settings("enabled=1\n");
    {
        Harness h(true);
        CHECK(runtime.trackersCreated==2);
        CHECK(runtime.chainedUnobstructed[0]&&runtime.chainedUnobstructed[1]);
        CHECK(h.logged("HAND_TRACKING_READY data_source=1"));
        h.tracking.close();
        CHECK(runtime.trackersDestroyed==2);
    }
}

void test_rejected_data_source_retries_without_it(){
    reset_runtime();write_settings("enabled=1\n");
    runtime.rejectDataSource=true;
    Harness h(true);
    CHECK(h.logged("HAND_TRACKING_DATA_SOURCE_REJECTED"));
    CHECK(h.logged("HAND_TRACKING_READY data_source=0"));
    CHECK(runtime.trackersCreated==2);
    h.read_for(0,60);
    runtime.shape[1]=pinch(gx_hands::INDEX);
    const GxInput in=h.read_for(0,80);
    CHECK(in.trigger[1]>=.7f);
    const GxInput controller=h.read(2);
    CHECK(controller.trigger[1]==.2f);
}

void test_hands_drive_input_without_controllers(){
    reset_runtime();write_settings("enabled=1\n");
    Harness h(false);
    h.read_for(0,80);
    runtime.shape[1]=pinch(gx_hands::INDEX);
    runtime.shape[0]=fist();
    const GxInput in=h.read_for(0,80);
    CHECK(in.active_hands==3);
    CHECK(in.trigger[1]>=.7f);
    CHECK(in.grip[0]==1.f);
    CHECK(!(in.buttons&GX_B));
    CHECK(h.logged("[R] HAND_INPUT source=hands"));
}

std::wstring test_channel(const wchar_t* suffix){
    return L"Local\\GTAVXR_HandDiagnostics_test_"+std::to_wstring(GetCurrentProcessId())+L"_"+suffix;
}

size_t count_logged(const Harness& h,const std::string& text){
    size_t n=0;
    for(const auto& l:h.lines)if(l.find(text)!=std::string::npos)++n;
    return n;
}

bool event_seen(const gx_diag::Frame& f,const char* text){
    for(const auto& e:f.events)if(e.serial&&std::strstr(e.text,text))return true;
    return false;
}

void test_diagnostics_reach_a_visualizer(){
    reset_runtime();write_settings("enabled=1\n");
    Harness h(true);
    const std::wstring name=test_channel(L"reach");
    h.tracking.set_diagnostic_channel(name);
    gx_diag::ChannelReader reader;
    CHECK(reader.open(name));
    auto frame=std::make_unique<gx_diag::Frame>();
    h.read(0);
    h.read(0);
    CHECK(reader.read(*frame,gx_diag::channel_micros())==gx_diag::READ_NO_PRODUCER);
    gx_diag::ReadStatus status=gx_diag::READ_UNAVAILABLE;
    const ULONGLONG end=GetTickCount64()+120;
    runtime.shape[1]=pinch(gx_hands::INDEX);
    do{status=reader.read(*frame,gx_diag::channel_micros());h.read(0);Sleep(5);}while(GetTickCount64()<end);
    status=reader.read(*frame,gx_diag::channel_micros());
    CHECK(status==gx_diag::READ_OK||status==gx_diag::READ_UNCHANGED);
    CHECK(h.tracking.visualizer_connected());
    CHECK(h.logged("VISUALIZER_CONNECTED pid="));
    CHECK(h.logged("DIAGNOSTICS_CHANNEL_OPEN"));
    CHECK(frame->source==gx_diag::SOURCE_BRIDGE&&frame->producerPid==GetCurrentProcessId());
    CHECK(frame->trackerStatus==gx_hands::TRACKER_READY&&frame->dataSourceEnabled);
    CHECK(frame->hands[1].located&&frame->hands[1].pinchFinger==gx_hands::INDEX);
    CHECK(frame->hands[1].merged.trigger>=.7f);
    CHECK(frame->status==gx_diag::STATUS_WORKING);
    CHECK(event_seen(*frame,"PINCH on finger=index"));
}

void test_visualizer_loss_leaves_input_unchanged(){
    reset_runtime();write_settings("enabled=1\n");
    Harness h(false);
    const std::wstring name=test_channel(L"loss");
    h.tracking.set_diagnostic_channel(name);
    runtime.shape[0]=fist();
    h.read_for(0,60);
    const GxInput alone=h.read(0);
    auto frame=std::make_unique<gx_diag::Frame>();
    {
        gx_diag::ChannelReader reader;reader.open(name);
        const ULONGLONG end=GetTickCount64()+60;
        do{reader.read(*frame,gx_diag::channel_micros());h.read(0);Sleep(5);}while(GetTickCount64()<end);
        CHECK(h.tracking.visualizer_connected());
        const GxInput watched=h.read(0);
        CHECK(std::memcmp(&alone,&watched,sizeof(GxInput))==0);
    }
    const GxInput closed=h.read(0);
    CHECK(std::memcmp(&alone,&closed,sizeof(GxInput))==0);
    CHECK(!h.tracking.visualizer_connected());
    CHECK(h.logged("VISUALIZER_DISCONNECTED"));
    gx_diag::ChannelReader crashed;crashed.open(name);
    crashed.read(*frame,gx_diag::channel_micros());
    h.read(0);
    CHECK(h.tracking.visualizer_connected());
    const ULONGLONG end=GetTickCount64()+2300;
    do{h.read(0);Sleep(20);}while(GetTickCount64()<end);
    CHECK(!h.tracking.visualizer_connected());
    CHECK(count_logged(h,"VISUALIZER_DISCONNECTED")==2);
    gx_diag::ChannelReader again;again.open(name);
    again.read(*frame,gx_diag::channel_micros());
    h.read(0);
    const gx_diag::ReadStatus status=again.read(*frame,gx_diag::channel_micros());
    CHECK(status==gx_diag::READ_OK);
    CHECK(count_logged(h,"VISUALIZER_CONNECTED")==3);
    CHECK(frame->hands[0].gripOn);
}

void test_diagnostics_can_be_turned_off(){
    reset_runtime();write_settings("enabled=1\ndiagnostics=0\n");
    Harness h(false);
    const std::wstring name=test_channel(L"off");
    h.tracking.set_diagnostic_channel(name);
    gx_diag::ChannelReader reader;reader.open(name);
    auto frame=std::make_unique<gx_diag::Frame>();
    for(int k=0;k<5;++k){reader.read(*frame,gx_diag::channel_micros());h.read(0);}
    CHECK(reader.read(*frame,gx_diag::channel_micros())==gx_diag::READ_NO_PRODUCER);
    CHECK(!h.logged("DIAGNOSTICS_CHANNEL_OPEN"));
    CHECK(!h.tracking.visualizer_connected());
}

void test_no_settings_file_publishes_nothing(){
    reset_runtime();remove_settings();
    Harness h(false);
    const std::wstring name=test_channel(L"nosettings");
    h.tracking.set_diagnostic_channel(name);
    gx_diag::ChannelReader reader;reader.open(name);
    auto frame=std::make_unique<gx_diag::Frame>();
    for(int k=0;k<5;++k){reader.read(*frame,gx_diag::channel_micros());h.read(0);}
    CHECK(reader.read(*frame,gx_diag::channel_micros())==gx_diag::READ_NO_PRODUCER);
    CHECK(!h.logged("DIAGNOSTICS_CHANNEL_OPEN"));
}

void test_controller_wins_without_data_source(){
    reset_runtime();write_settings("enabled=1\n");
    Harness h(false);
    runtime.shape[1]=pinch(gx_hands::INDEX);
    const GxInput expected=h.controller_input(2);
    const GxInput in=h.read_for(2,80);
    CHECK(in.trigger[1]==expected.trigger[1]);
    CHECK(in.buttons&GX_B);
    CHECK(in.active_hands&1);
}

void test_optical_data_source_takes_over_from_idle_controllers(){
    reset_runtime();write_settings("enabled=1\n");
    Harness h(true);
    h.read_for(2,60);
    runtime.shape[1]=pinch(gx_hands::INDEX);
    const GxInput in=h.read_for(2,80);
    CHECK(in.trigger[1]>=.7f);
    CHECK(!(in.buttons&GX_B));
}

void test_controller_data_source_is_not_used(){
    reset_runtime();write_settings("enabled=1\n");
    Harness h(true);
    runtime.dataSource[1]=XR_HAND_TRACKING_DATA_SOURCE_CONTROLLER_EXT;
    runtime.shape[1]=pinch(gx_hands::INDEX);
    const GxInput in=h.read_for(2,80);
    CHECK(in.trigger[1]==.2f);
    CHECK(in.buttons&GX_B);
}

void test_simple_controller_profile_counts_as_hands(){
    reset_runtime();write_settings("enabled=1\n");
    Harness h(false);
    runtime.currentProfile[1]=path_of("/interaction_profiles/khr/simple_controller");
    h.tracking.profiles_changed();
    GxInput in=h.read_for(2,60);
    CHECK(in.trigger[1]==0);
    CHECK(!(in.buttons&GX_B));
    runtime.shape[1]=pinch(gx_hands::INDEX);
    in=h.read_for(2,80);
    CHECK(in.trigger[1]>=.7f);
}

void test_tracking_loss_releases_then_returns_control(){
    reset_runtime();write_settings("enabled=1\ntracking_grace_ms=50\nrelease_ms=100\n");
    Harness h(false);
    h.read_for(0,40);
    runtime.shape[0]=fist();
    GxInput in=h.read_for(0,60);
    CHECK(in.grip[0]==1.f);
    runtime.handActive[0]=false;
    in=h.read_for(0,80);
    CHECK((in.active_hands&1)&&in.grip[0]==0);
    in=h.read_for(0,120);
    CHECK(!(in.active_hands&1));
    const GxInput controllers=h.controller_input(1);
    in=h.read(1);
    CHECK(in.stick[0][1]==controllers.stick[0][1]);
}

void test_session_not_live_releases(){
    reset_runtime();write_settings("enabled=1\ntracking_grace_ms=0\nrelease_ms=60\n");
    Harness h(false);
    h.read_for(0,40);
    runtime.shape[1]=fist();
    GxInput in=h.read_for(0,60);
    CHECK(in.grip[1]==1.f);
    in=h.read(0,false);
    in=h.read(0,false);
    CHECK(in.grip[1]==0);
}

void test_locate_failure_is_tracking_loss(){
    reset_runtime();write_settings("enabled=1\ntracking_grace_ms=0\nrelease_ms=50\n");
    Harness h(false);
    runtime.shape[1]=fist();
    h.read_for(0,60);
    runtime.failLocate=true;
    const GxInput in=h.read_for(0,120);
    CHECK(!(in.active_hands&2));
    CHECK(h.logged("HAND_LOCATE_FAILED"));
}

void test_unsupported_system_and_failed_trackers_are_harmless(){
    reset_runtime();write_settings("enabled=1\n");
    runtime.supportsHandTracking=false;
    {
        Harness h(false);
        CHECK(runtime.trackersCreated==0);
        CHECK(h.logged("HAND_TRACKING_UNAVAILABLE reason=system"));
        const GxInput expected=h.controller_input(3);
        const GxInput in=h.read(3);
        CHECK(std::memcmp(&in,&expected,sizeof(in))==0);
    }
    reset_runtime();runtime.failTrackerCreation=true;
    {
        Harness h(false);
        CHECK(h.logged("HAND_TRACKING_UNAVAILABLE reason=tracker"));
        CHECK(runtime.trackersDestroyed==runtime.trackersCreated);
        const GxInput expected=h.controller_input(0);
        const GxInput in=h.read(0);
        CHECK(std::memcmp(&in,&expected,sizeof(in))==0);
    }
}

void test_poses_follow_owned_hands_only(){
    reset_runtime();write_settings("enabled=1\nsmoothing_percent=0\n");
    Harness h(false);
    h.read_for(1,40);
    GxHandTargets targets{};targets.size=sizeof(targets);targets.version=1;
    targets.valid_mask=1;targets.local[0].x=7;targets.local[0].qw=1;
    h.tracking.apply_poses(targets,h.space,XrTime(1000000000),false);
    CHECK(targets.valid_mask==3);
    CHECK(targets.local[0].x==7);
    CHECK(std::abs(targets.local[1].x-.2)<.02);
    CHECK(std::abs(targets.local[1].qx*targets.local[1].qx+targets.local[1].qy*targets.local[1].qy+
                   targets.local[1].qz*targets.local[1].qz+targets.local[1].qw*targets.local[1].qw-1)<1e-6);
    GxHandTargets aim{};aim.size=sizeof(aim);aim.version=1;
    h.tracking.apply_poses(aim,h.space,XrTime(1000000000),true);
    CHECK(aim.valid_mask==2);
    runtime.handActive[1]=false;
    GxHandTargets lostTargets{};lostTargets.size=sizeof(lostTargets);lostTargets.version=1;lostTargets.valid_mask=2;lostTargets.local[1].x=3;
    h.read(1);
    h.tracking.apply_poses(lostTargets,h.space,XrTime(1000000000),false);
    CHECK(!(lostTargets.valid_mask&2));
    CHECK(lostTargets.local[1].x==0);
}

void test_hot_reload_disable_releases(){
    reset_runtime();write_settings("enabled=1\nrelease_ms=100\n");
    Harness h(false);
    runtime.shape[1]=fist();
    GxInput in=h.read_for(0,80);
    CHECK(in.grip[1]==1.f);
    Sleep(1100);
    write_settings("enabled=0\nrelease_ms=100\n");
    in=h.read_for(0,1200);
    CHECK(h.logged("HAND_SETTINGS present=1 enabled=0"));
    CHECK(!(in.active_hands&2));
    CHECK(in.grip[1]==0);
    Sleep(1100);
    write_settings("enabled=1\n");
    in=h.read_for(0,1200);
    CHECK(in.grip[1]==1.f);
}

}

int main(){
    wchar_t temp[MAX_PATH]={};
    GetTempPathW(MAX_PATH,temp);
    settingsDirectory=std::wstring(temp)+L"gtavxr-hand-tests\\";
    CreateDirectoryW(settingsDirectory.c_str(),nullptr);
    SetEnvironmentVariableW(L"GTAVXR_HAND_TRACKING_SETTINGS",(settingsDirectory+L"hand-tracking.ini").c_str());
    const std::vector<std::pair<const char*,std::function<void()>>> tests={
        {"extension_selection",test_extension_selection},
        {"settings_path_defaults_to_bridge_folder",test_settings_path_defaults_to_bridge_folder},
        {"settings_file_controls_request",test_settings_file_controls_request},
        {"disabled_mode_leaves_input_untouched",test_disabled_mode_leaves_input_untouched},
        {"trackers_request_optical_data",test_trackers_request_optical_data},
        {"rejected_data_source_retries_without_it",test_rejected_data_source_retries_without_it},
        {"hands_drive_input_without_controllers",test_hands_drive_input_without_controllers},
        {"controller_wins_without_data_source",test_controller_wins_without_data_source},
        {"optical_data_source_takes_over_from_idle_controllers",test_optical_data_source_takes_over_from_idle_controllers},
        {"controller_data_source_is_not_used",test_controller_data_source_is_not_used},
        {"simple_controller_profile_counts_as_hands",test_simple_controller_profile_counts_as_hands},
        {"tracking_loss_releases_then_returns_control",test_tracking_loss_releases_then_returns_control},
        {"session_not_live_releases",test_session_not_live_releases},
        {"locate_failure_is_tracking_loss",test_locate_failure_is_tracking_loss},
        {"unsupported_system_and_failed_trackers_are_harmless",test_unsupported_system_and_failed_trackers_are_harmless},
        {"poses_follow_owned_hands_only",test_poses_follow_owned_hands_only},
        {"hot_reload_disable_releases",test_hot_reload_disable_releases},
        {"diagnostics_reach_a_visualizer",test_diagnostics_reach_a_visualizer},
        {"visualizer_loss_leaves_input_unchanged",test_visualizer_loss_leaves_input_unchanged},
        {"diagnostics_can_be_turned_off",test_diagnostics_can_be_turned_off},
        {"no_settings_file_publishes_nothing",test_no_settings_file_publishes_nothing},
    };
    for(const auto& t:tests){
        const int before=failures;
        t.second();
        std::printf("%s %s\n",failures==before?"PASS":"FAIL",t.first);
    }
    remove_settings();
    RemoveDirectoryW(settingsDirectory.c_str());
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
