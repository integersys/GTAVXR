#include <windows.h>
#include <openxr/openxr.h>
#include <openxr/openxr_loader_negotiation.h>
#include "../../bridge/actions.h"
#include "../../bridge/hand_synthetic.h"
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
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

const char kLayerName[]="XR_APILAYER_GTAVXR_hand_tracking";

struct ControllerHand {
    bool active=false;
    float trigger=0,grip=0,stick[2]={0,0};
    bool primary=false,secondary=false,click=false,menu=false;
};

struct Runtime {
    std::vector<std::string> enabledExtensions;
    bool rejectHandExtension=false;
    bool offerDataSource=false;
    bool offerHandTracking=true;
    std::map<std::string,XrPath> paths;
    std::map<uint64_t,std::string> actionNames;
    std::map<uint64_t,std::pair<std::string,unsigned>> actionSpaces;
    std::map<uint64_t,XrReferenceSpaceType> referenceSpaces;
    uint64_t nextHandle=1000;
    ControllerHand controller[2];
    bool handActive[2]={false,false};
    HandShape shape[2];
    gx_hands::Vec3 handPosition[2]={gx_hands::vec(-.2,1.1,-.35),gx_hands::vec(.2,1.1,-.35)};
    XrTime displayTime=1000000000;
    bool focusedEventPending=true;
    XrSession session{};
    int syncCount=0;
};

Runtime rt;

XrPath path_for(const std::string& text){
    auto it=rt.paths.find(text);
    if(it!=rt.paths.end())return it->second;
    const XrPath p=XrPath(rt.paths.size()+1);
    rt.paths[text]=p;return p;
}

unsigned hand_for(XrPath path){return path==path_for("/user/hand/right")?1u:0u;}

template<class T> T handle(){return reinterpret_cast<T>(uintptr_t(++rt.nextHandle));}

XrResult XRAPI_CALL m_string_to_path(XrInstance,const char* text,XrPath* out){*out=path_for(text);return XR_SUCCESS;}
XrResult XRAPI_CALL m_enumerate_extensions(const char*,uint32_t capacity,uint32_t* count,XrExtensionProperties* out){
    std::vector<std::string> names{"XR_KHR_D3D11_enable"};
    if(rt.offerHandTracking)names.push_back("XR_EXT_hand_tracking");
    if(rt.offerDataSource)names.push_back("XR_EXT_hand_tracking_data_source");
    *count=uint32_t(names.size());
    if(!capacity)return XR_SUCCESS;
    for(uint32_t i=0;i<*count&&i<capacity;++i){std::memset(out[i].extensionName,0,sizeof(out[i].extensionName));std::strcpy(out[i].extensionName,names[i].c_str());}
    return XR_SUCCESS;
}
XrResult XRAPI_CALL m_destroy_instance(XrInstance){return XR_SUCCESS;}
XrResult XRAPI_CALL m_instance_properties(XrInstance,XrInstanceProperties* p){
    p->runtimeVersion=XR_MAKE_VERSION(2,5,7);
    std::strcpy(p->runtimeName,"GTAVXR Mock Runtime");
    return XR_SUCCESS;
}
XrResult XRAPI_CALL m_create_session(XrInstance,const XrSessionCreateInfo*,XrSession* s){*s=handle<XrSession>();rt.session=*s;return XR_SUCCESS;}
XrResult XRAPI_CALL m_destroy_session(XrSession){return XR_SUCCESS;}
XrResult XRAPI_CALL m_create_action_set(XrInstance,const XrActionSetCreateInfo*,XrActionSet* s){*s=handle<XrActionSet>();return XR_SUCCESS;}
XrResult XRAPI_CALL m_destroy_action_set(XrActionSet){return XR_SUCCESS;}
XrResult XRAPI_CALL m_create_action(XrActionSet,const XrActionCreateInfo* info,XrAction* a){
    *a=handle<XrAction>();rt.actionNames[uint64_t(uintptr_t(*a))]=info->actionName;return XR_SUCCESS;
}
XrResult XRAPI_CALL m_suggest(XrInstance,const XrInteractionProfileSuggestedBinding*){return XR_SUCCESS;}
XrResult XRAPI_CALL m_attach(XrSession,const XrSessionActionSetsAttachInfo*){return XR_SUCCESS;}
XrResult XRAPI_CALL m_sync(XrSession,const XrActionsSyncInfo*){++rt.syncCount;return XR_SUCCESS;}
std::string name_of(XrAction a){return rt.actionNames[uint64_t(uintptr_t(a))];}
XrResult XRAPI_CALL m_get_boolean(XrSession,const XrActionStateGetInfo* get,XrActionStateBoolean* s){
    const ControllerHand& c=rt.controller[hand_for(get->subactionPath)];const std::string n=name_of(get->action);
    s->isActive=c.active;
    s->currentState=c.active&&((n=="primary"&&c.primary)||(n=="secondary"&&c.secondary)||(n=="stick_click"&&c.click)||(n=="menu"&&c.menu));
    s->changedSinceLastSync=XR_FALSE;s->lastChangeTime=0;return XR_SUCCESS;
}
XrResult XRAPI_CALL m_get_float(XrSession,const XrActionStateGetInfo* get,XrActionStateFloat* s){
    const ControllerHand& c=rt.controller[hand_for(get->subactionPath)];const std::string n=name_of(get->action);
    s->isActive=c.active;s->currentState=c.active?(n=="trigger"?c.trigger:c.grip):0.f;return XR_SUCCESS;
}
XrResult XRAPI_CALL m_get_vector(XrSession,const XrActionStateGetInfo* get,XrActionStateVector2f* s){
    const ControllerHand& c=rt.controller[hand_for(get->subactionPath)];
    s->isActive=c.active;s->currentState.x=c.active?c.stick[0]:0.f;s->currentState.y=c.active?c.stick[1]:0.f;return XR_SUCCESS;
}
XrResult XRAPI_CALL m_get_pose(XrSession,const XrActionStateGetInfo* get,XrActionStatePose* s){
    s->isActive=rt.controller[hand_for(get->subactionPath)].active;return XR_SUCCESS;
}
XrResult XRAPI_CALL m_create_action_space(XrSession,const XrActionSpaceCreateInfo* info,XrSpace* s){
    *s=handle<XrSpace>();rt.actionSpaces[uint64_t(uintptr_t(*s))]={name_of(info->action),hand_for(info->subactionPath)};return XR_SUCCESS;
}
XrResult XRAPI_CALL m_create_reference_space(XrSession,const XrReferenceSpaceCreateInfo* info,XrSpace* s){
    *s=handle<XrSpace>();rt.referenceSpaces[uint64_t(uintptr_t(*s))]=info->referenceSpaceType;return XR_SUCCESS;
}
XrResult XRAPI_CALL m_destroy_space(XrSpace){return XR_SUCCESS;}
XrResult XRAPI_CALL m_locate_space(XrSpace space,XrSpace,XrTime,XrSpaceLocation* l){
    const uint64_t key=uint64_t(uintptr_t(space));
    l->locationFlags=0;l->pose=XrPosef{{0,0,0,1},{0,0,0}};
    constexpr XrSpaceLocationFlags all=XR_SPACE_LOCATION_POSITION_VALID_BIT|XR_SPACE_LOCATION_ORIENTATION_VALID_BIT|
        XR_SPACE_LOCATION_POSITION_TRACKED_BIT|XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
    if(rt.referenceSpaces.count(key)&&rt.referenceSpaces[key]==XR_REFERENCE_SPACE_TYPE_VIEW){l->pose.position={0,1.6f,0};l->locationFlags=all;}
    if(rt.actionSpaces.count(key)){
        const unsigned h=rt.actionSpaces[key].second;
        if(rt.controller[h].active){l->pose.position={9.f,9.f,9.f};l->locationFlags=all;}
    }
    return XR_SUCCESS;
}
XrResult XRAPI_CALL m_apply_haptic(XrSession,const XrHapticActionInfo*,const XrHapticBaseHeader*){return XR_SUCCESS;}
XrResult XRAPI_CALL m_stop_haptic(XrSession,const XrHapticActionInfo*){return XR_SUCCESS;}
XrResult XRAPI_CALL m_wait_frame(XrSession,const XrFrameWaitInfo*,XrFrameState* s){
    rt.displayTime+=11111111;s->predictedDisplayTime=rt.displayTime;s->predictedDisplayPeriod=11111111;s->shouldRender=XR_TRUE;return XR_SUCCESS;
}
XrResult XRAPI_CALL m_poll_event(XrInstance,XrEventDataBuffer* e){
    if(!rt.focusedEventPending)return XR_EVENT_UNAVAILABLE;
    rt.focusedEventPending=false;
    auto* s=reinterpret_cast<XrEventDataSessionStateChanged*>(e);
    s->type=XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED;s->next=nullptr;s->session=rt.session;s->state=XR_SESSION_STATE_FOCUSED;s->time=0;
    return XR_SUCCESS;
}
XrResult XRAPI_CALL m_system_properties(XrInstance,XrSystemId,XrSystemProperties* p){
    for(auto* n=reinterpret_cast<XrBaseOutStructure*>(p->next);n;n=n->next)
        if(n->type==XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT)reinterpret_cast<XrSystemHandTrackingPropertiesEXT*>(n)->supportsHandTracking=XR_TRUE;
    return XR_SUCCESS;
}
XrResult XRAPI_CALL m_create_tracker(XrSession,const XrHandTrackerCreateInfoEXT* info,XrHandTrackerEXT* t){
    *t=reinterpret_cast<XrHandTrackerEXT>(uintptr_t(info->hand==XR_HAND_RIGHT_EXT?0x201:0x200));return XR_SUCCESS;
}
XrResult XRAPI_CALL m_destroy_tracker(XrHandTrackerEXT){return XR_SUCCESS;}
XrResult XRAPI_CALL m_locate_joints(XrHandTrackerEXT tracker,const XrHandJointsLocateInfoEXT*,XrHandJointLocationsEXT* locations){
    const unsigned h=unsigned(reinterpret_cast<uintptr_t>(tracker)-0x200);
    for(auto* next=reinterpret_cast<XrBaseOutStructure*>(locations->next);next;next=next->next)
        if(next->type==XR_TYPE_HAND_TRACKING_DATA_SOURCE_STATE_EXT){
            auto* source=reinterpret_cast<XrHandTrackingDataSourceStateEXT*>(next);
            source->isActive=rt.handActive[h];source->dataSource=XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT;
        }
    locations->isActive=rt.handActive[h];
    if(!rt.handActive[h])return XR_SUCCESS;
    const gx_hands::HandSample sample=make_hand(h,rt.handPosition[h],gx_hands::Quat(),rt.shape[h]);
    for(uint32_t j=0;j<locations->jointCount;++j){
        XrHandJointLocationEXT& out=locations->jointLocations[j];const gx_hands::Joint& in=sample.joints[j];
        out.locationFlags=XR_SPACE_LOCATION_POSITION_VALID_BIT|XR_SPACE_LOCATION_ORIENTATION_VALID_BIT|XR_SPACE_LOCATION_POSITION_TRACKED_BIT|XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
        out.pose.position={float(in.position.x),float(in.position.y),float(in.position.z)};
        out.pose.orientation={float(in.orientation.x),float(in.orientation.y),float(in.orientation.z),float(in.orientation.w)};
        out.radius=.01f;
    }
    return XR_SUCCESS;
}
XrResult XRAPI_CALL m_current_profile(XrSession,XrPath,XrInteractionProfileState* s){s->interactionProfile=XR_NULL_PATH;return XR_SUCCESS;}

const std::map<std::string,PFN_xrVoidFunction>& mock_table(){
    static const std::map<std::string,PFN_xrVoidFunction> table={
        {"xrStringToPath",reinterpret_cast<PFN_xrVoidFunction>(&m_string_to_path)},
        {"xrEnumerateInstanceExtensionProperties",reinterpret_cast<PFN_xrVoidFunction>(&m_enumerate_extensions)},
        {"xrDestroyInstance",reinterpret_cast<PFN_xrVoidFunction>(&m_destroy_instance)},
        {"xrGetInstanceProperties",reinterpret_cast<PFN_xrVoidFunction>(&m_instance_properties)},
        {"xrCreateSession",reinterpret_cast<PFN_xrVoidFunction>(&m_create_session)},
        {"xrDestroySession",reinterpret_cast<PFN_xrVoidFunction>(&m_destroy_session)},
        {"xrCreateActionSet",reinterpret_cast<PFN_xrVoidFunction>(&m_create_action_set)},
        {"xrDestroyActionSet",reinterpret_cast<PFN_xrVoidFunction>(&m_destroy_action_set)},
        {"xrCreateAction",reinterpret_cast<PFN_xrVoidFunction>(&m_create_action)},
        {"xrSuggestInteractionProfileBindings",reinterpret_cast<PFN_xrVoidFunction>(&m_suggest)},
        {"xrAttachSessionActionSets",reinterpret_cast<PFN_xrVoidFunction>(&m_attach)},
        {"xrSyncActions",reinterpret_cast<PFN_xrVoidFunction>(&m_sync)},
        {"xrGetActionStateBoolean",reinterpret_cast<PFN_xrVoidFunction>(&m_get_boolean)},
        {"xrGetActionStateFloat",reinterpret_cast<PFN_xrVoidFunction>(&m_get_float)},
        {"xrGetActionStateVector2f",reinterpret_cast<PFN_xrVoidFunction>(&m_get_vector)},
        {"xrGetActionStatePose",reinterpret_cast<PFN_xrVoidFunction>(&m_get_pose)},
        {"xrCreateActionSpace",reinterpret_cast<PFN_xrVoidFunction>(&m_create_action_space)},
        {"xrCreateReferenceSpace",reinterpret_cast<PFN_xrVoidFunction>(&m_create_reference_space)},
        {"xrDestroySpace",reinterpret_cast<PFN_xrVoidFunction>(&m_destroy_space)},
        {"xrLocateSpace",reinterpret_cast<PFN_xrVoidFunction>(&m_locate_space)},
        {"xrApplyHapticFeedback",reinterpret_cast<PFN_xrVoidFunction>(&m_apply_haptic)},
        {"xrStopHapticFeedback",reinterpret_cast<PFN_xrVoidFunction>(&m_stop_haptic)},
        {"xrWaitFrame",reinterpret_cast<PFN_xrVoidFunction>(&m_wait_frame)},
        {"xrPollEvent",reinterpret_cast<PFN_xrVoidFunction>(&m_poll_event)},
        {"xrGetSystemProperties",reinterpret_cast<PFN_xrVoidFunction>(&m_system_properties)},
        {"xrCreateHandTrackerEXT",reinterpret_cast<PFN_xrVoidFunction>(&m_create_tracker)},
        {"xrDestroyHandTrackerEXT",reinterpret_cast<PFN_xrVoidFunction>(&m_destroy_tracker)},
        {"xrLocateHandJointsEXT",reinterpret_cast<PFN_xrVoidFunction>(&m_locate_joints)},
        {"xrGetCurrentInteractionProfile",reinterpret_cast<PFN_xrVoidFunction>(&m_current_profile)},
    };
    return table;
}

XrResult XRAPI_CALL m_get_proc(XrInstance,const char* name,PFN_xrVoidFunction* f){
    auto it=mock_table().find(name);
    *f=it==mock_table().end()?nullptr:it->second;
    return *f?XR_SUCCESS:XR_ERROR_FUNCTION_UNSUPPORTED;
}

XrResult XRAPI_CALL m_create_layer_instance(const XrInstanceCreateInfo* info,const XrApiLayerCreateInfo*,XrInstance* instance){
    rt.enabledExtensions.assign(info->enabledExtensionNames,info->enabledExtensionNames+info->enabledExtensionCount);
    if(rt.rejectHandExtension)for(const auto& e:rt.enabledExtensions)if(e=="XR_EXT_hand_tracking")return XR_ERROR_EXTENSION_NOT_PRESENT;
    *instance=handle<XrInstance>();
    return XR_SUCCESS;
}

PFN_xrGetInstanceProcAddr layerGetProc{};
PFN_xrCreateApiLayerInstance layerCreate{};
std::wstring settingsFile;

void write_settings(const std::string& text){
    const HANDLE file=CreateFileW(settingsFile.c_str(),GENERIC_WRITE,0,nullptr,CREATE_ALWAYS,FILE_ATTRIBUTE_NORMAL,nullptr);
    DWORD written=0;WriteFile(file,text.data(),DWORD(text.size()),&written,nullptr);CloseHandle(file);
}

bool has_extension(const char* name){
    for(const auto& e:rt.enabledExtensions)if(e==name)return true;
    return false;
}

XrInstance create_instance(const char* application,const char* extension="XR_KHR_D3D11_enable"){
    XrApiLayerNextInfo next{};
    next.structType=XR_LOADER_INTERFACE_STRUCT_API_LAYER_NEXT_INFO;next.structVersion=XR_API_LAYER_NEXT_INFO_STRUCT_VERSION;
    next.structSize=sizeof(next);std::strcpy(next.layerName,kLayerName);
    next.nextGetInstanceProcAddr=&m_get_proc;next.nextCreateApiLayerInstance=&m_create_layer_instance;
    XrApiLayerCreateInfo layer{};
    layer.structType=XR_LOADER_INTERFACE_STRUCT_API_LAYER_CREATE_INFO;layer.structVersion=XR_API_LAYER_CREATE_INFO_STRUCT_VERSION;
    layer.structSize=sizeof(layer);layer.nextInfo=&next;
    XrInstanceCreateInfo info{XR_TYPE_INSTANCE_CREATE_INFO};
    std::strcpy(info.applicationInfo.applicationName,application);
    info.applicationInfo.apiVersion=XR_API_VERSION_1_0;
    info.enabledExtensionCount=1;info.enabledExtensionNames=&extension;
    XrInstance instance=XR_NULL_HANDLE;
    return XR_SUCCEEDED(layerCreate(&info,&layer,&instance))?instance:XR_NULL_HANDLE;
}

template<class F> F proc(XrInstance instance,const char* name){
    PFN_xrVoidFunction f=nullptr;layerGetProc(instance,name,&f);return reinterpret_cast<F>(f);
}

struct Game {
    XrInstance instance{};
    XrSession session{};
    native_xr::Actions actions;
    XrSpace local=reinterpret_cast<XrSpace>(uintptr_t(0x77));

    explicit Game(const char* application="GTAVXR Native"){
        instance=create_instance(application);
        XrSessionCreateInfo info{XR_TYPE_SESSION_CREATE_INFO};info.systemId=1;
        proc<PFN_xrCreateSession>(instance,"xrCreateSession")(instance,&info,&session);
        actions.initialize(layerGetProc,instance,session);
        XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
        proc<PFN_xrPollEvent>(instance,"xrPollEvent")(instance,&event);
    }

    ~Game(){
        actions.close_spaces();
        proc<PFN_xrDestroySession>(instance,"xrDestroySession")(session);
        actions.close();
        proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
    }

    GxInput read(){
        XrFrameWaitInfo wait{XR_TYPE_FRAME_WAIT_INFO};XrFrameState state{XR_TYPE_FRAME_STATE};
        proc<PFN_xrWaitFrame>(instance,"xrWaitFrame")(session,&wait,&state);
        return actions.read(true,true);
    }

    GxInput read_for(DWORD milliseconds){
        GxInput last{};const ULONGLONG end=GetTickCount64()+milliseconds;
        do{last=read();Sleep(5);}while(GetTickCount64()<end);
        return last;
    }
};

void reset_runtime(){
    rt=Runtime();
    for(auto& s:rt.shape)s=open_hand();
}

void test_negotiation_rejects_wrong_layer_name(HMODULE layer){
    auto negotiate=reinterpret_cast<PFN_xrNegotiateLoaderApiLayerInterface>(GetProcAddress(layer,"xrNegotiateLoaderApiLayerInterface"));
    XrNegotiateLoaderInfo loader{};loader.structType=XR_LOADER_INTERFACE_STRUCT_LOADER_INFO;loader.structVersion=XR_LOADER_INFO_STRUCT_VERSION;
    loader.structSize=sizeof(loader);loader.minInterfaceVersion=1;loader.maxInterfaceVersion=1;
    loader.minApiVersion=XR_API_VERSION_1_0;loader.maxApiVersion=XR_CURRENT_API_VERSION;
    XrNegotiateApiLayerRequest request{};request.structType=XR_LOADER_INTERFACE_STRUCT_API_LAYER_REQUEST;
    request.structVersion=XR_API_LAYER_INFO_STRUCT_VERSION;request.structSize=sizeof(request);
    CHECK(negotiate(&loader,"XR_APILAYER_other",&request)==XR_ERROR_INITIALIZATION_FAILED);
    CHECK(negotiate(&loader,kLayerName,&request)==XR_SUCCESS);
    CHECK(request.getInstanceProcAddr&&request.createApiLayerInstance);
    CHECK(request.layerInterfaceVersion==1);
    layerGetProc=request.getInstanceProcAddr;layerCreate=request.createApiLayerInstance;
}

void test_other_applications_pass_through(){
    reset_runtime();write_settings("enabled=1\n");
    const XrInstance other=create_instance("Some Other App");
    CHECK(other!=XR_NULL_HANDLE);
    CHECK(!has_extension("XR_EXT_hand_tracking"));
    CHECK(proc<PFN_xrSyncActions>(other,"xrSyncActions")==&m_sync);
    CHECK(proc<PFN_xrLocateSpace>(other,"xrLocateSpace")==&m_locate_space);
    proc<PFN_xrDestroyInstance>(other,"xrDestroyInstance")(other);
}

void test_disabled_settings_pass_through(){
    reset_runtime();write_settings("enabled=0\n");
    const XrInstance instance=create_instance("GTAVXR Native");
    CHECK(!has_extension("XR_EXT_hand_tracking"));
    CHECK(proc<PFN_xrSyncActions>(instance,"xrSyncActions")==&m_sync);
    proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
}

void test_size_query_instance_is_not_changed(){
    reset_runtime();write_settings("enabled=1\n");
    const XrInstance instance=create_instance("GTAVXR Native Size Query");
    CHECK(!has_extension("XR_EXT_hand_tracking"));
    proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
}

void test_runtime_refusing_extension_still_starts(){
    reset_runtime();write_settings("enabled=1\n");rt.rejectHandExtension=true;
    const XrInstance instance=create_instance("GTAVXR Native");
    CHECK(instance!=XR_NULL_HANDLE);
    CHECK(!has_extension("XR_EXT_hand_tracking"));
    CHECK(proc<PFN_xrSyncActions>(instance,"xrSyncActions")==&m_sync);
    proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
}

void test_reused_instance_handle_becomes_active(){
    reset_runtime();write_settings("enabled=1\n");
    const uint64_t start=rt.nextHandle;
    const XrInstance query=create_instance("GTAVXR Native Size Query");
    proc<PFN_xrDestroyInstance>(query,"xrDestroyInstance")(query);
    rt.nextHandle=start;
    const XrInstance session=create_instance("GTAVXR Native");
    CHECK(session==query);
    CHECK(has_extension("XR_EXT_hand_tracking"));
    CHECK(proc<PFN_xrSyncActions>(session,"xrSyncActions")!=&m_sync);
    proc<PFN_xrDestroyInstance>(session,"xrDestroyInstance")(session);
}

void test_controllers_unchanged_through_layer(){
    reset_runtime();write_settings("enabled=1\n");rt.offerDataSource=true;
    Game game;
    CHECK(has_extension("XR_EXT_hand_tracking")&&has_extension("XR_EXT_hand_tracking_data_source"));
    rt.controller[0].active=rt.controller[1].active=true;
    rt.controller[0].stick[1]=.5f;rt.controller[1].trigger=.25f;rt.controller[1].primary=true;rt.controller[0].click=true;
    const GxInput in=game.read_for(60);
    CHECK(in.active_hands==3);
    CHECK(in.stick[0][1]==.5f&&in.trigger[1]==.25f);
    CHECK(in.buttons==(GX_A|GX_LCLICK));
    GxPose poses[2];
    CHECK(game.actions.locate(game.local,rt.displayTime,poses)==3);
    CHECK(poses[1].x==9);
}

void test_bare_hands_drive_bridge_actions(){
    reset_runtime();write_settings("enabled=1\nsmoothing_percent=0\n");
    Game game;
    rt.handActive[0]=rt.handActive[1]=true;
    GxInput in=game.read_for(60);
    CHECK(in.active_hands==3);
    CHECK(in.buttons==0&&in.trigger[1]==0&&in.grip[0]==0);
    rt.shape[1]=pinch(gx_hands::INDEX);rt.shape[0]=fist();
    in=game.read_for(80);
    CHECK(in.trigger[1]>=.7f);
    CHECK(in.grip[0]==1.f);
    rt.shape[1]=pinch(gx_hands::RING);rt.shape[0]=open_hand();
    in=game.read_for(200);
    CHECK(in.buttons&GX_A);
    CHECK(in.trigger[1]==0&&in.grip[0]==0);
    GxPose poses[2];
    const uint32_t mask=game.actions.locate(game.local,rt.displayTime,poses);
    CHECK(mask==3);
    CHECK(std::abs(poses[1].x-.2)<.03&&std::abs(poses[0].x+.2)<.03);
    GxPose aims[2];
    CHECK(game.actions.locate(game.local,rt.displayTime,aims,true)==3);
}

void test_both_middle_pinches_reach_bridge_as_both_clicks(){
    reset_runtime();write_settings("enabled=1\n");
    Game game;
    rt.handActive[0]=rt.handActive[1]=true;
    game.read_for(60);
    rt.shape[0]=pinch(gx_hands::MIDDLE);rt.shape[1]=pinch(gx_hands::MIDDLE);
    GxInput in=game.read_for(120);
    CHECK(in.reserved&GX_INPUT_BOTH_CLICKS);
    CHECK(!(in.buttons&(GX_LCLICK|GX_RCLICK)));
    in=game.read_for(400);
    CHECK((in.buttons&GX_LCLICK)&&(in.buttons&GX_RCLICK));
    CHECK(in.reserved&GX_INPUT_BOTH_CLICKS);
}

void test_hand_loss_releases_through_bridge(){
    reset_runtime();write_settings("enabled=1\ntracking_grace_ms=40\nrelease_ms=80\n");
    Game game;
    rt.handActive[1]=true;
    game.read_for(60);
    rt.shape[1]=fist();
    GxInput in=game.read_for(80);
    CHECK(in.grip[1]==1.f);
    rt.handActive[1]=false;
    in=game.read_for(70);
    CHECK((in.active_hands&2)&&in.grip[1]==0);
    in=game.read_for(120);
    CHECK(!(in.active_hands&2));
    GxPose poses[2];
    CHECK(!(game.actions.locate(game.local,rt.displayTime,poses)&2));
}

std::wstring logFile(){
    const size_t slash=settingsFile.find_last_of(L"/\\");
    return settingsFile.substr(0,slash+1)+L"gtavxr_hand_layer.log";
}

std::string read_log(){
    std::string text;
    const HANDLE file=CreateFileW(logFile().c_str(),GENERIC_READ,FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,nullptr,
                                  OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,nullptr);
    if(file==INVALID_HANDLE_VALUE)return text;
    char buffer[8192];DWORD read=0;
    while(ReadFile(file,buffer,sizeof(buffer),&read,nullptr)&&read)text.append(buffer,read);
    CloseHandle(file);
    return text;
}

bool logged_after(const std::string& text,size_t from,const char* marker){
    return text.find(marker,from)!=std::string::npos;
}

void test_log_follows_startup_and_session(){
    reset_runtime();write_settings("enabled=1\nlog_level=debug\n");rt.offerDataSource=true;
    const size_t start=read_log().size();
    {
        Game game;
        rt.handActive[0]=rt.handActive[1]=true;
        game.read_for(60);
        rt.shape[1]=pinch(gx_hands::INDEX);
        game.read_for(80);
    }
    const std::string text=read_log();
    CHECK(text.find("LAYER_LOADED name=XR_APILAYER_GTAVXR_hand_tracking interface=1")!=std::string::npos);
    const char* markers[]={
        "INSTANCE_REQUEST app=\"GTAVXR Native\" app_version=0 engine=\"\" api=1.0.",
        "extensions=XR_KHR_D3D11_enable",
        "RUNTIME_EXTENSIONS count=3 XR_EXT_hand_tracking=1 XR_EXT_hand_tracking_data_source=1",
        "RUNTIME_EXTENSION_LIST XR_KHR_D3D11_enable,XR_EXT_hand_tracking,XR_EXT_hand_tracking_data_source",
        "LAYER_ENABLES_EXTENSIONS XR_KHR_D3D11_enable,XR_EXT_hand_tracking,XR_EXT_hand_tracking_data_source",
        "INSTANCE_CREATED result=XR_SUCCESS(0)",
        "RUNTIME name=\"GTAVXR Mock Runtime\" version=2.5.7",
        "LAYER_INSTANCE active=1 data_source=1",
        "SESSION_CREATED count=1",
        "HAND_SETTINGS_FILE path=",
        "HAND_TRACKING_SYSTEM name=",
        "HAND_TRACKING_READY data_source=1",
        "SESSION_STATE from=XR_SESSION_STATE_UNKNOWN to=XR_SESSION_STATE_FOCUSED",
        "SESSION_FOCUS gained",
        "[L] TRACKING_ACQUIRED",
        "[R] HAND_INPUT source=hands",
        "[R] PINCH on finger=index",
        "HAND_TRACKERS_DESTROYED",
        "SESSION_DESTROYED",
        "INSTANCE_DESTROYED"};
    size_t position=start;
    for(const char* marker:markers){
        const size_t found=text.find(marker,start);
        if(found==std::string::npos){std::printf("MISSING %s\n",marker);CHECK(false);continue;}
        CHECK(found>=position||std::string(marker).find("TRACKING")!=std::string::npos||std::string(marker).find("HAND_")!=std::string::npos);
        position=found;
    }
    CHECK(text.find(" INFO  [-] ",start)!=std::string::npos);
    CHECK(text.find("\r\n",start)!=std::string::npos);
}

void test_log_names_bypass_reasons(){
    reset_runtime();write_settings("enabled=0\n");
    size_t start=read_log().size();
    XrInstance instance=create_instance("GTAVXR Native");
    proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
    CHECK(logged_after(read_log(),start,"LAYER_BYPASS reason=settings_disabled"));
    reset_runtime();write_settings("enabled=1\n");
    start=read_log().size();
    instance=create_instance("GTAVXR Native","XR_EXT_hand_tracking");
    proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
    CHECK(logged_after(read_log(),start,"LAYER_BYPASS reason=application_uses_hand_tracking"));
    reset_runtime();write_settings("enabled=1\n");rt.offerHandTracking=false;
    start=read_log().size();
    instance=create_instance("GTAVXR Native");
    proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
    std::string text=read_log();
    CHECK(logged_after(text,start,"WARN  [-] RUNTIME_EXTENSIONS count=1 XR_EXT_hand_tracking=0"));
    CHECK(logged_after(text,start,"LAYER_BYPASS reason=runtime_has_no_hand_tracking"));
    reset_runtime();write_settings("enabled=1\n");rt.rejectHandExtension=true;
    start=read_log().size();
    instance=create_instance("GTAVXR Native");
    proc<PFN_xrDestroyInstance>(instance,"xrDestroyInstance")(instance);
    text=read_log();
    CHECK(logged_after(text,start,"INSTANCE_CREATE_FAILED result=XR_ERROR_EXTENSION_NOT_PRESENT(-9) meaning=\"the runtime does not offer this extension\" retry=without_hand_tracking"));
    CHECK(logged_after(text,start,"LAYER_BYPASS reason=runtime_rejected_hand_tracking"));
}

void test_other_applications_write_nothing(){
    reset_runtime();write_settings("enabled=1\nlog_level=trace\n");
    const std::string before=read_log();
    const XrInstance other=create_instance("Some Other App");
    proc<PFN_xrDestroyInstance>(other,"xrDestroyInstance")(other);
    CHECK(read_log()==before);
}

void test_log_continues_and_closes_between_instances(){
    reset_runtime();write_settings("enabled=1\n");
    const std::string before=read_log();
    {Game game;}
    const std::string after=read_log();
    CHECK(after.size()>before.size()&&after.compare(0,before.size(),before)==0);
    const std::wstring moved=logFile()+L".moved";
    CHECK(MoveFileExW(logFile().c_str(),moved.c_str(),MOVEFILE_REPLACE_EXISTING)!=0);
    MoveFileExW(moved.c_str(),logFile().c_str(),MOVEFILE_REPLACE_EXISTING);
    {Game game;}
    CHECK(read_log().compare(0,after.size(),after)==0);
}

void test_error_level_keeps_log_quiet(){
    reset_runtime();write_settings("enabled=1\nlog_level=error\n");
    const size_t start=read_log().size();
    {
        Game game;
        rt.handActive[0]=true;
        game.read_for(60);
    }
    CHECK(read_log().size()==start);
    write_settings("enabled=1\nlog_level=info\n");
}

void test_controller_pickup_takes_over(){
    reset_runtime();write_settings("enabled=1\n");
    Game game;
    rt.handActive[1]=true;
    game.read_for(60);
    rt.shape[1]=pinch(gx_hands::INDEX);
    GxInput in=game.read_for(80);
    CHECK(in.trigger[1]>=.7f);
    rt.handActive[1]=false;rt.controller[1].active=true;rt.controller[1].trigger=.1f;
    in=game.read_for(30);
    CHECK(in.trigger[1]==.1f);
    GxPose poses[2];
    CHECK(game.actions.locate(game.local,rt.displayTime,poses)&2);
    CHECK(poses[1].x==9);
}

}

int main(){
    wchar_t temp[MAX_PATH]={};
    GetTempPathW(MAX_PATH,temp);
    settingsFile=std::wstring(temp)+L"gtavxr-layer-test.ini";
    SetEnvironmentVariableW(L"GTAVXR_HAND_TRACKING_SETTINGS",settingsFile.c_str());
    HMODULE layer=LoadLibraryW(L"gtavxr_hand_layer.dll");
    if(!layer){std::printf("LAYER_LOAD_FAILED %lu\n",GetLastError());return 2;}
    test_negotiation_rejects_wrong_layer_name(layer);
    const std::vector<std::pair<const char*,std::function<void()>>> tests={
        {"other_applications_pass_through",test_other_applications_pass_through},
        {"disabled_settings_pass_through",test_disabled_settings_pass_through},
        {"size_query_instance_is_not_changed",test_size_query_instance_is_not_changed},
        {"runtime_refusing_extension_still_starts",test_runtime_refusing_extension_still_starts},
        {"reused_instance_handle_becomes_active",test_reused_instance_handle_becomes_active},
        {"controllers_unchanged_through_layer",test_controllers_unchanged_through_layer},
        {"bare_hands_drive_bridge_actions",test_bare_hands_drive_bridge_actions},
        {"both_middle_pinches_reach_bridge_as_both_clicks",test_both_middle_pinches_reach_bridge_as_both_clicks},
        {"hand_loss_releases_through_bridge",test_hand_loss_releases_through_bridge},
        {"controller_pickup_takes_over",test_controller_pickup_takes_over},
        {"log_follows_startup_and_session",test_log_follows_startup_and_session},
        {"log_names_bypass_reasons",test_log_names_bypass_reasons},
        {"other_applications_write_nothing",test_other_applications_write_nothing},
        {"log_continues_and_closes_between_instances",test_log_continues_and_closes_between_instances},
        {"error_level_keeps_log_quiet",test_error_level_keeps_log_quiet},
    };
    for(const auto& t:tests){
        const int before=failures;
        t.second();
        std::printf("%s %s\n",failures==before?"PASS":"FAIL",t.first);
    }
    DeleteFileW(settingsFile.c_str());
    FreeLibrary(layer);
    if(!GetEnvironmentVariableW(L"GTAVXR_KEEP_TEST_LOG",nullptr,0))DeleteFileW(logFile().c_str());
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
