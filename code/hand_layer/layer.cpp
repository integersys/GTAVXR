#include <windows.h>
#include <openxr/openxr.h>
#include <openxr/openxr_loader_negotiation.h>
#include "../bridge/hand_tracking.h"
#include "../bridge/hand_log_file.h"
#include "layer_actions.h"
#include <filesystem>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace {

const char kLayerName[]="XR_APILAYER_GTAVXR_hand_tracking";
const char kApplicationName[]="GTAVXR Native";

struct NextApi {
    PFN_xrGetInstanceProcAddr getProc{};
    PFN_xrDestroyInstance destroyInstance{};
    PFN_xrCreateSession createSession{};
    PFN_xrDestroySession destroySession{};
    PFN_xrCreateActionSet createActionSet{};
    PFN_xrCreateAction createAction{};
    PFN_xrSyncActions syncActions{};
    PFN_xrGetActionStateBoolean getBoolean{};
    PFN_xrGetActionStateFloat getFloat{};
    PFN_xrGetActionStateVector2f getVector{};
    PFN_xrGetActionStatePose getPose{};
    PFN_xrCreateActionSpace createActionSpace{};
    PFN_xrDestroySpace destroySpace{};
    PFN_xrLocateSpace locateSpace{};
    PFN_xrWaitFrame waitFrame{};
    PFN_xrPollEvent pollEvent{};
    PFN_xrStringToPath stringToPath{};
    PFN_xrCreateReferenceSpace createReferenceSpace{};
    PFN_xrGetSystemProperties getSystemProperties{};
    PFN_xrGetInstanceProperties getInstanceProperties{};
};

struct TrackedAction {
    XrAction action{};
    gx_layer::Role role=gx_layer::ROLE_NONE;
};

struct TrackedSpace {
    XrSpace space{};
    bool aim=false;
    unsigned hand=0;
};

struct SessionState {
    XrSession session{};
    native_xr::HandTracking hands;
    XrSpace local{};
    XrSpace view{};
    XrTime displayTime=0;
    XrDuration displayPeriod=0;
    XrSessionState state=XR_SESSION_STATE_UNKNOWN;
    GxInput merged{};
    GxInput previous{};
    unsigned overrideMask=0;
    XrTime syncTime=0;
};

struct InstanceState {
    XrInstance instance{};
    bool active=false;
    bool logged=false;
    unsigned sessions=0;
    std::string runtimeName;
    uint64_t runtimeVersion=0;
    NextApi next;
    native_xr::HandExtensions extensions;
    XrPath handPaths[2]{};
    std::vector<XrActionSet> controlSets;
    std::vector<TrackedAction> actions;
    std::vector<TrackedSpace> spaces;
    std::unique_ptr<SessionState> session;
};

std::mutex lock;
std::vector<std::unique_ptr<InstanceState>>& instances=*new std::vector<std::unique_ptr<InstanceState>>();
PFN_xrGetInstanceProcAddr lastNextGetProc{};
gx_hands::LogFile& logFile=*new gx_hands::LogFile();
gx_hands::EventLog& events=*new gx_hands::EventLog();
const wchar_t kLogStartedVariable[]=L"GTAVXR_HAND_LAYER_LOG_STARTED";
bool logOpened=false;
std::mutex logOpenLock;
uint32_t negotiatedInterface=0;
XrVersion negotiatedApi=0;

std::wstring layer_module_path(){
    HMODULE self=nullptr;wchar_t module[MAX_PATH]={};
    if(GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                          reinterpret_cast<LPCWSTR>(&layer_module_path),&self)&&GetModuleFileNameW(self,module,MAX_PATH)<MAX_PATH)
        return module;
    return std::wstring();
}

void close_log(){
    std::lock_guard<std::mutex> guard(logOpenLock);
    if(!logOpened)return;
    logOpened=false;
    logFile.close();
}

uint64_t log_limit(const gx_hands::Settings& settings){
    return uint64_t(settings.logMaxKilobytes*1024);
}

void open_log(const gx_hands::Settings& settings){
    std::lock_guard<std::mutex> guard(logOpenLock);
    events.set_level(settings.logLevel);
    if(logOpened){logFile.set_limit(log_limit(settings));return;}
    logOpened=true;
    const std::filesystem::path path=std::filesystem::path(native_xr::hand_settings_folder())/L"gtavxr_hand_layer.log";
    const bool continuing=GetEnvironmentVariableW(kLogStartedVariable,nullptr,0)>0;
    const bool opened=logFile.open(path,log_limit(settings),continuing);
    logFile.set_deferred(true);
    SetEnvironmentVariableW(kLogStartedVariable,L"1");
    events.set_sink([opened](gx_hands::LogLevel level,const std::string& line){
        logFile.append(level,line);
        if(!opened&&level<=gx_hands::LOG_WARNING)OutputDebugStringA((line+"\n").c_str());
    });
    events.write(gx_hands::LOG_INFO,-1,"LAYER_LOADED",std::string("name=")+kLayerName+" interface="+std::to_string(negotiatedInterface)+
                 " api="+gx_hands::xr_version_text(negotiatedApi)+" module=\""+native_xr::utf8(layer_module_path())+"\" log=\""+
                 native_xr::utf8(path.wstring())+"\" level="+gx_hands::level_name(settings.logLevel)+
                 " max_kb="+std::to_string(uint64_t(settings.logMaxKilobytes)));
}

InstanceState* find_instance(XrInstance instance){
    for(auto& i:instances)if(i->instance==instance)return i.get();
    return nullptr;
}

InstanceState* find_session(XrSession session,SessionState*& state){
    for(auto& i:instances)if(i->session&&i->session->session==session){state=i->session.get();return i.get();}
    state=nullptr;return nullptr;
}

InstanceState* find_set(XrActionSet set){
    for(auto& i:instances)for(XrActionSet s:i->controlSets)if(s==set)return i.get();
    return nullptr;
}

const TrackedAction* find_action(InstanceState& i,XrAction action){
    for(const auto& a:i.actions)if(a.action==action)return &a;
    return nullptr;
}

bool hand_of(const InstanceState& i,XrPath path,unsigned& hand){
    for(unsigned h=0;h<2;++h)if(path!=XR_NULL_PATH&&path==i.handPaths[h]){hand=h;return true;}
    return false;
}

template<class F> bool load(PFN_xrGetInstanceProcAddr getProc,XrInstance instance,const char* name,F& target){
    PFN_xrVoidFunction raw=nullptr;
    const XrResult result=getProc(instance,name,&raw);
    if(XR_FAILED(result)||!raw){
        if(instance)events.write(gx_hands::LOG_ERROR,-1,"LAYER_FUNCTION_MISSING",std::string("name=")+name+" "+
                                 gx_hands::xr_result_text(XR_FAILED(result)?result:XR_ERROR_FUNCTION_UNSUPPORTED));
        return false;
    }
    target=reinterpret_cast<F>(raw);
    return true;
}

bool load_next(InstanceState& i){
    NextApi& n=i.next;
    return load(n.getProc,i.instance,"xrDestroyInstance",n.destroyInstance)&&
        load(n.getProc,i.instance,"xrCreateSession",n.createSession)&&
        load(n.getProc,i.instance,"xrDestroySession",n.destroySession)&&
        load(n.getProc,i.instance,"xrCreateActionSet",n.createActionSet)&&
        load(n.getProc,i.instance,"xrCreateAction",n.createAction)&&
        load(n.getProc,i.instance,"xrSyncActions",n.syncActions)&&
        load(n.getProc,i.instance,"xrGetActionStateBoolean",n.getBoolean)&&
        load(n.getProc,i.instance,"xrGetActionStateFloat",n.getFloat)&&
        load(n.getProc,i.instance,"xrGetActionStateVector2f",n.getVector)&&
        load(n.getProc,i.instance,"xrGetActionStatePose",n.getPose)&&
        load(n.getProc,i.instance,"xrCreateActionSpace",n.createActionSpace)&&
        load(n.getProc,i.instance,"xrDestroySpace",n.destroySpace)&&
        load(n.getProc,i.instance,"xrLocateSpace",n.locateSpace)&&
        load(n.getProc,i.instance,"xrWaitFrame",n.waitFrame)&&
        load(n.getProc,i.instance,"xrPollEvent",n.pollEvent)&&
        load(n.getProc,i.instance,"xrStringToPath",n.stringToPath)&&
        load(n.getProc,i.instance,"xrCreateReferenceSpace",n.createReferenceSpace)&&
        load(n.getProc,i.instance,"xrGetSystemProperties",n.getSystemProperties);
}

bool requested(const XrInstanceCreateInfo& info,const char* extension){
    for(uint32_t k=0;k<info.enabledExtensionCount;++k)
        if(info.enabledExtensionNames[k]&&!std::strcmp(info.enabledExtensionNames[k],extension))return true;
    return false;
}

bool target_application(const XrInstanceCreateInfo& info){
    return !std::strcmp(info.applicationInfo.applicationName,kApplicationName);
}

const char* bypass_reason(const XrInstanceCreateInfo& info,bool settingsPresent,const gx_hands::Settings& settings){
    if(requested(info,XR_EXT_HAND_TRACKING_EXTENSION_NAME))return "application_uses_hand_tracking";
    if(!settingsPresent)return "settings_missing";
    if(!settings.enabled)return "settings_disabled";
    return nullptr;
}

std::string name_list(const std::vector<const char*>& names){
    std::string text;
    for(const char* n:names){if(!text.empty())text+=',';text+=n?n:"";}
    return text.empty()?"none":text;
}

void log_instance_request(const XrInstanceCreateInfo& info){
    const XrApplicationInfo& app=info.applicationInfo;
    std::vector<const char*> names(info.enabledExtensionNames,info.enabledExtensionNames+info.enabledExtensionCount);
    events.write(gx_hands::LOG_INFO,-1,"INSTANCE_REQUEST",std::string("app=\"")+app.applicationName+"\" app_version="+
                 std::to_string(app.applicationVersion)+" engine=\""+app.engineName+"\" api="+gx_hands::xr_version_text(app.apiVersion)+
                 " extensions="+name_list(names));
}

void log_runtime_extensions(const std::vector<XrExtensionProperties>& available,XrResult result){
    if(XR_FAILED(result)){
        events.write(gx_hands::LOG_WARNING,-1,"RUNTIME_EXTENSIONS_FAILED",gx_hands::xr_result_text(result));
        return;
    }
    const bool tracking=native_xr::runtime_has_extension(available,XR_EXT_HAND_TRACKING_EXTENSION_NAME);
    const bool source=native_xr::runtime_has_extension(available,XR_EXT_HAND_TRACKING_DATA_SOURCE_EXTENSION_NAME);
    events.write(tracking?gx_hands::LOG_INFO:gx_hands::LOG_WARNING,-1,"RUNTIME_EXTENSIONS",
                 "count="+std::to_string(available.size())+" "+XR_EXT_HAND_TRACKING_EXTENSION_NAME+"="+(tracking?"1":"0")+" "+
                 XR_EXT_HAND_TRACKING_DATA_SOURCE_EXTENSION_NAME+"="+(source?"1":"0"));
    events.write(gx_hands::LOG_DEBUG,-1,"RUNTIME_EXTENSION_LIST",native_xr::extension_list(available));
}

void log_runtime(InstanceState& i){
    if(!i.next.getInstanceProperties)return;
    XrInstanceProperties properties{XR_TYPE_INSTANCE_PROPERTIES};
    const XrResult result=i.next.getInstanceProperties(i.instance,&properties);
    if(XR_FAILED(result)){
        events.write(gx_hands::LOG_WARNING,-1,"RUNTIME_PROPERTIES_FAILED",gx_hands::xr_result_text(result));
        return;
    }
    i.runtimeName=properties.runtimeName;
    i.runtimeVersion=properties.runtimeVersion;
    events.write(gx_hands::LOG_INFO,-1,"RUNTIME",std::string("name=\"")+properties.runtimeName+"\" version="+
                 gx_hands::xr_version_text(properties.runtimeVersion));
}

void read_controller(InstanceState& i,SessionState& s,GxInput& in){
    in=GxInput{};in.size=sizeof(in);in.version=1;
    for(const auto& a:i.actions){
        for(unsigned h=0;h<2;++h){
            XrActionStateGetInfo get{XR_TYPE_ACTION_STATE_GET_INFO};get.action=a.action;get.subactionPath=i.handPaths[h];
            if(a.role==gx_layer::ROLE_STICK){
                XrActionStateVector2f v{XR_TYPE_ACTION_STATE_VECTOR2F};
                if(XR_SUCCEEDED(i.next.getVector(s.session,&get,&v)))gx_layer::record_stick(in,h,v.isActive!=0,v.currentState.x,v.currentState.y);
            }else if(a.role==gx_layer::ROLE_TRIGGER||a.role==gx_layer::ROLE_GRIP){
                XrActionStateFloat v{XR_TYPE_ACTION_STATE_FLOAT};
                if(XR_SUCCEEDED(i.next.getFloat(s.session,&get,&v)))gx_layer::record_float(in,a.role,h,v.isActive!=0,v.currentState);
            }else if(gx_layer::button_for(a.role,h)){
                XrActionStateBoolean v{XR_TYPE_ACTION_STATE_BOOLEAN};
                if(XR_SUCCEEDED(i.next.getBoolean(s.session,&get,&v)))gx_layer::record_boolean(in,a.role,h,v.isActive!=0,v.currentState!=0);
            }
        }
    }
}

void read_head(InstanceState& i,SessionState& s,XrTime time,GxInput& in){
    if(!s.local||!s.view||time<=0)return;
    XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
    if(XR_FAILED(i.next.locateSpace(s.view,s.local,time,&location)))return;
    constexpr XrSpaceLocationFlags required=XR_SPACE_LOCATION_POSITION_VALID_BIT|XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
    if((location.locationFlags&required)!=required)return;
    const XrPosef& p=location.pose;
    GxPose head{p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w};
    if(gx_pose::validate(head)==gx_pose::Rejected)return;
    in.head=head;in.head_valid=1;
}

void update_hands(InstanceState& i,SessionState& s,bool synced){
    GxInput in;
    read_controller(i,s,in);
    const XrTime time=s.displayTime?s.displayTime+s.displayPeriod:0;
    const bool live=synced&&time>0&&s.state==XR_SESSION_STATE_FOCUSED;
    if(live)read_head(i,s,time,in);
    s.hands.apply_input(in,s.local,time,live,false);
    s.previous=s.merged;
    s.merged=in;
    s.overrideMask=s.hands.override_mask();
    s.syncTime=time;
}

XrSpace create_reference_space(InstanceState& i,SessionState& s,XrReferenceSpaceType type,const char* name){
    XrReferenceSpaceCreateInfo create{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    create.poseInReferenceSpace.orientation.w=1;
    create.referenceSpaceType=type;
    XrSpace space=XR_NULL_HANDLE;
    const XrResult result=i.next.createReferenceSpace(s.session,&create,&space);
    if(XR_FAILED(result)){
        events.write(gx_hands::LOG_ERROR,-1,"REFERENCE_SPACE_FAILED",std::string("type=")+name+" "+gx_hands::xr_result_text(result));
        return XR_NULL_HANDLE;
    }
    return space;
}

void create_session_spaces(InstanceState& i,SessionState& s){
    s.local=create_reference_space(i,s,XR_REFERENCE_SPACE_TYPE_LOCAL,"local");
    s.view=create_reference_space(i,s,XR_REFERENCE_SPACE_TYPE_VIEW,"view");
}

void close_session(InstanceState& i){
    if(!i.session)return;
    SessionState& s=*i.session;
    s.hands.close();
    if(s.view)i.next.destroySpace(s.view);
    if(s.local)i.next.destroySpace(s.local);
    i.session.reset();
    i.spaces.clear();
    events.write(gx_hands::LOG_INFO,-1,"SESSION_DESTROYED");
    logFile.flush();
}

XrResult XRAPI_CALL layer_destroy_instance(XrInstance instance){
    PFN_xrDestroyInstance next=nullptr;
    {
        std::lock_guard<std::mutex> guard(lock);
        InstanceState* i=find_instance(instance);
        if(!i)return XR_ERROR_HANDLE_INVALID;
        next=i->next.destroyInstance;
        if(!next&&!load(i->next.getProc,instance,"xrDestroyInstance",next))return XR_ERROR_HANDLE_INVALID;
        close_session(*i);
        if(i->logged){events.write(gx_hands::LOG_INFO,-1,"INSTANCE_DESTROYED");logFile.flush();}
        for(auto it=instances.begin();it!=instances.end();++it)if(it->get()==i){instances.erase(it);break;}
        bool anyLogged=false;
        for(const auto& remaining:instances)anyLogged|=remaining->logged;
        if(!anyLogged)close_log();
    }
    return next(instance);
}

XrResult XRAPI_CALL layer_create_session(XrInstance instance,const XrSessionCreateInfo* info,XrSession* session){
    std::lock_guard<std::mutex> guard(lock);
    InstanceState* i=find_instance(instance);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.createSession(instance,info,session);
    if(XR_FAILED(result)){
        events.write(gx_hands::LOG_ERROR,-1,"SESSION_CREATE_FAILED",gx_hands::xr_result_text(result));
        return result;
    }
    if(!info)return result;
    if(i->session){
        events.write(gx_hands::LOG_WARNING,-1,"SESSION_IGNORED","reason=second_session_while_first_is_open");
        return result;
    }
    ++i->sessions;
    events.write(gx_hands::LOG_INFO,-1,i->sessions>1?"SESSION_RECREATED":"SESSION_CREATED",
                 "count="+std::to_string(i->sessions)+" "+gx_hands::xr_result_text(result));
    auto state=std::make_unique<SessionState>();
    state->session=*session;
    state->hands.set_diagnostic_source(gx_diag::SOURCE_LAYER);
    state->hands.configure(events);
    state->hands.set_runtime(i->runtimeName,i->runtimeVersion);
    state->hands.initialize(i->next.getProc,instance,info->systemId,*session,i->extensions,i->next.getSystemProperties);
    create_session_spaces(*i,*state);
    i->session=std::move(state);
    return result;
}

XrResult XRAPI_CALL layer_destroy_session(XrSession session){
    std::lock_guard<std::mutex> guard(lock);
    SessionState* s=nullptr;
    InstanceState* i=find_session(session,s);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    close_session(*i);
    return i->next.destroySession(session);
}

XrResult XRAPI_CALL layer_create_action_set(XrInstance instance,const XrActionSetCreateInfo* info,XrActionSet* set){
    std::lock_guard<std::mutex> guard(lock);
    InstanceState* i=find_instance(instance);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.createActionSet(instance,info,set);
    if(XR_SUCCEEDED(result)&&info&&gx_layer::controls_set(info->actionSetName))i->controlSets.push_back(*set);
    return result;
}

XrResult XRAPI_CALL layer_create_action(XrActionSet set,const XrActionCreateInfo* info,XrAction* action){
    std::lock_guard<std::mutex> guard(lock);
    InstanceState* i=find_set(set);
    if(!i){
        for(auto& candidate:instances)if(candidate->active)return candidate->next.createAction(set,info,action);
        return XR_ERROR_HANDLE_INVALID;
    }
    const XrResult result=i->next.createAction(set,info,action);
    if(XR_FAILED(result)||!info)return result;
    TrackedAction tracked;tracked.action=*action;tracked.role=gx_layer::role_for(info->actionName);
    if(tracked.role!=gx_layer::ROLE_NONE)i->actions.push_back(tracked);
    return result;
}

XrResult XRAPI_CALL layer_sync_actions(XrSession session,const XrActionsSyncInfo* info){
    XrResult result=XR_SUCCESS;
    {
        std::lock_guard<std::mutex> guard(lock);
        SessionState* s=nullptr;
        InstanceState* i=find_session(session,s);
        if(!i)return XR_ERROR_HANDLE_INVALID;
        result=i->next.syncActions(session,info);
        if(XR_FAILED(result))return result;
        update_hands(*i,*s,result==XR_SUCCESS);
    }
    logFile.tick();
    return result;
}

bool owned(InstanceState* i,SessionState* s,const XrActionStateGetInfo* get,const TrackedAction*& action,unsigned& hand){
    if(!i||!s||!get)return false;
    action=find_action(*i,get->action);
    return action&&hand_of(*i,get->subactionPath,hand)&&(s->overrideMask&(1u<<hand));
}

XrResult XRAPI_CALL layer_get_boolean(XrSession session,const XrActionStateGetInfo* get,XrActionStateBoolean* state){
    std::lock_guard<std::mutex> guard(lock);
    SessionState* s=nullptr;
    InstanceState* i=find_session(session,s);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.getBoolean(session,get,state);
    const TrackedAction* action=nullptr;unsigned hand=0;
    if(XR_FAILED(result))return result;
    if(owned(i,s,get,action,hand)){
        const bool value=gx_layer::boolean_value(s->merged,action->role,hand);
        state->isActive=gx_layer::hand_active(s->merged,hand);
        state->currentState=state->isActive&&value;
        state->changedSinceLastSync=value!=gx_layer::boolean_value(s->previous,action->role,hand);
        state->lastChangeTime=s->syncTime;
    }
    return result;
}

XrResult XRAPI_CALL layer_get_float(XrSession session,const XrActionStateGetInfo* get,XrActionStateFloat* state){
    std::lock_guard<std::mutex> guard(lock);
    SessionState* s=nullptr;
    InstanceState* i=find_session(session,s);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.getFloat(session,get,state);
    const TrackedAction* action=nullptr;unsigned hand=0;
    if(XR_SUCCEEDED(result)&&owned(i,s,get,action,hand)){
        const float value=gx_layer::float_value(s->merged,action->role,hand);
        state->isActive=gx_layer::hand_active(s->merged,hand);
        state->currentState=state->isActive?value:0.f;
        state->changedSinceLastSync=value!=gx_layer::float_value(s->previous,action->role,hand);
        state->lastChangeTime=s->syncTime;
    }
    return result;
}

XrResult XRAPI_CALL layer_get_vector(XrSession session,const XrActionStateGetInfo* get,XrActionStateVector2f* state){
    std::lock_guard<std::mutex> guard(lock);
    SessionState* s=nullptr;
    InstanceState* i=find_session(session,s);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.getVector(session,get,state);
    const TrackedAction* action=nullptr;unsigned hand=0;
    if(XR_SUCCEEDED(result)&&owned(i,s,get,action,hand)&&action->role==gx_layer::ROLE_STICK){
        state->isActive=gx_layer::hand_active(s->merged,hand);
        state->currentState.x=state->isActive?s->merged.stick[hand][0]:0.f;
        state->currentState.y=state->isActive?s->merged.stick[hand][1]:0.f;
        state->changedSinceLastSync=s->merged.stick[hand][0]!=s->previous.stick[hand][0]||s->merged.stick[hand][1]!=s->previous.stick[hand][1];
        state->lastChangeTime=s->syncTime;
    }
    return result;
}

XrResult XRAPI_CALL layer_get_pose(XrSession session,const XrActionStateGetInfo* get,XrActionStatePose* state){
    std::lock_guard<std::mutex> guard(lock);
    SessionState* s=nullptr;
    InstanceState* i=find_session(session,s);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.getPose(session,get,state);
    const TrackedAction* action=nullptr;unsigned hand=0;
    if(XR_SUCCEEDED(result)&&owned(i,s,get,action,hand)&&gx_layer::pose_role(action->role))
        state->isActive=gx_layer::hand_active(s->merged,hand);
    return result;
}

XrResult XRAPI_CALL layer_create_action_space(XrSession session,const XrActionSpaceCreateInfo* info,XrSpace* space){
    std::lock_guard<std::mutex> guard(lock);
    SessionState* s=nullptr;
    InstanceState* i=find_session(session,s);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.createActionSpace(session,info,space);
    if(XR_FAILED(result)||!info)return result;
    const TrackedAction* action=find_action(*i,info->action);
    unsigned hand=0;
    const XrPosef& offset=info->poseInActionSpace;
    const bool identity=offset.position.x==0&&offset.position.y==0&&offset.position.z==0&&
        offset.orientation.x==0&&offset.orientation.y==0&&offset.orientation.z==0&&offset.orientation.w==1;
    if(action&&gx_layer::pose_role(action->role)&&identity&&hand_of(*i,info->subactionPath,hand)){
        TrackedSpace tracked;tracked.space=*space;tracked.aim=action->role==gx_layer::ROLE_AIM_POSE;tracked.hand=hand;
        i->spaces.push_back(tracked);
    }
    return result;
}

XrResult XRAPI_CALL layer_destroy_space(XrSpace space){
    std::lock_guard<std::mutex> guard(lock);
    for(auto& i:instances){
        if(!i->active)continue;
        for(auto it=i->spaces.begin();it!=i->spaces.end();++it)if(it->space==space){i->spaces.erase(it);break;}
        return i->next.destroySpace(space);
    }
    return XR_ERROR_HANDLE_INVALID;
}

XrResult XRAPI_CALL layer_locate_space(XrSpace space,XrSpace base,XrTime time,XrSpaceLocation* location){
    std::lock_guard<std::mutex> guard(lock);
    for(auto& i:instances){
        if(!i->active)continue;
        for(const auto& tracked:i->spaces){
            if(tracked.space!=space||!i->session||!(i->session->overrideMask&(1u<<tracked.hand)))continue;
            if(!location||location->type!=XR_TYPE_SPACE_LOCATION)return XR_ERROR_VALIDATION_FAILURE;
            for(auto* next=reinterpret_cast<XrBaseOutStructure*>(location->next);next;next=next->next)
                if(next->type==XR_TYPE_SPACE_VELOCITY)reinterpret_cast<XrSpaceVelocity*>(next)->velocityFlags=0;
            GxPose pose{};
            location->locationFlags=0;location->pose=XrPosef{{0,0,0,1},{0,0,0}};
            if(i->session->hands.hand_pose(tracked.hand,base,time,tracked.aim,pose)){
                location->pose.orientation={float(pose.qx),float(pose.qy),float(pose.qz),float(pose.qw)};
                location->pose.position={float(pose.x),float(pose.y),float(pose.z)};
                location->locationFlags=XR_SPACE_LOCATION_POSITION_VALID_BIT|XR_SPACE_LOCATION_ORIENTATION_VALID_BIT|
                    XR_SPACE_LOCATION_POSITION_TRACKED_BIT|XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
            }
            return XR_SUCCESS;
        }
        return i->next.locateSpace(space,base,time,location);
    }
    return XR_ERROR_HANDLE_INVALID;
}

XrResult XRAPI_CALL layer_wait_frame(XrSession session,const XrFrameWaitInfo* info,XrFrameState* state){
    PFN_xrWaitFrame next=nullptr;
    {
        std::lock_guard<std::mutex> guard(lock);
        SessionState* s=nullptr;
        InstanceState* i=find_session(session,s);
        if(!i)return XR_ERROR_HANDLE_INVALID;
        next=i->next.waitFrame;
    }
    const XrResult result=next(session,info,state);
    if(XR_SUCCEEDED(result)&&state){
        std::lock_guard<std::mutex> guard(lock);
        SessionState* s=nullptr;
        if(find_session(session,s)&&s){s->displayTime=state->predictedDisplayTime;s->displayPeriod=state->predictedDisplayPeriod;}
    }
    return result;
}

XrResult XRAPI_CALL layer_poll_event(XrInstance instance,XrEventDataBuffer* event){
    std::lock_guard<std::mutex> guard(lock);
    InstanceState* i=find_instance(instance);
    if(!i)return XR_ERROR_HANDLE_INVALID;
    const XrResult result=i->next.pollEvent(instance,event);
    if(result!=XR_SUCCESS||!event||!i->session)return result;
    if(event->type==XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED){
        const auto& changed=*reinterpret_cast<const XrEventDataSessionStateChanged*>(event);
        if(changed.session==i->session->session){
            i->session->state=changed.state;
            i->session->hands.session_state(changed.state);
            if(changed.state==XR_SESSION_STATE_STOPPING||changed.state==XR_SESSION_STATE_EXITING)logFile.flush();
        }
    }
    if(event->type==XR_TYPE_EVENT_DATA_INTERACTION_PROFILE_CHANGED)i->session->hands.profiles_changed();
    return result;
}

struct Hook {const char* name;PFN_xrVoidFunction function;};

const Hook* hooks(size_t& count){
    static const Hook table[]={
        {"xrDestroyInstance",reinterpret_cast<PFN_xrVoidFunction>(&layer_destroy_instance)},
        {"xrCreateSession",reinterpret_cast<PFN_xrVoidFunction>(&layer_create_session)},
        {"xrDestroySession",reinterpret_cast<PFN_xrVoidFunction>(&layer_destroy_session)},
        {"xrCreateActionSet",reinterpret_cast<PFN_xrVoidFunction>(&layer_create_action_set)},
        {"xrCreateAction",reinterpret_cast<PFN_xrVoidFunction>(&layer_create_action)},
        {"xrSyncActions",reinterpret_cast<PFN_xrVoidFunction>(&layer_sync_actions)},
        {"xrGetActionStateBoolean",reinterpret_cast<PFN_xrVoidFunction>(&layer_get_boolean)},
        {"xrGetActionStateFloat",reinterpret_cast<PFN_xrVoidFunction>(&layer_get_float)},
        {"xrGetActionStateVector2f",reinterpret_cast<PFN_xrVoidFunction>(&layer_get_vector)},
        {"xrGetActionStatePose",reinterpret_cast<PFN_xrVoidFunction>(&layer_get_pose)},
        {"xrCreateActionSpace",reinterpret_cast<PFN_xrVoidFunction>(&layer_create_action_space)},
        {"xrDestroySpace",reinterpret_cast<PFN_xrVoidFunction>(&layer_destroy_space)},
        {"xrLocateSpace",reinterpret_cast<PFN_xrVoidFunction>(&layer_locate_space)},
        {"xrWaitFrame",reinterpret_cast<PFN_xrVoidFunction>(&layer_wait_frame)},
        {"xrPollEvent",reinterpret_cast<PFN_xrVoidFunction>(&layer_poll_event)},
    };
    count=sizeof(table)/sizeof(table[0]);
    return table;
}

XrResult XRAPI_CALL layer_get_instance_proc_addr(XrInstance instance,const char* name,PFN_xrVoidFunction* function){
    if(!name||!function)return XR_ERROR_VALIDATION_FAILURE;
    if(!std::strcmp(name,"xrGetInstanceProcAddr")){
        *function=reinterpret_cast<PFN_xrVoidFunction>(&layer_get_instance_proc_addr);
        return XR_SUCCESS;
    }
    PFN_xrGetInstanceProcAddr next=nullptr;
    bool active=false;
    {
        std::lock_guard<std::mutex> guard(lock);
        InstanceState* i=find_instance(instance);
        if(i){next=i->next.getProc;active=i->active;}
        else next=lastNextGetProc;
    }
    if(next&&!std::strcmp(name,"xrDestroyInstance")){
        *function=reinterpret_cast<PFN_xrVoidFunction>(&layer_destroy_instance);
        return XR_SUCCESS;
    }
    if(active){
        size_t count=0;const Hook* table=hooks(count);
        for(size_t k=0;k<count;++k)if(!std::strcmp(table[k].name,name)){*function=table[k].function;return XR_SUCCESS;}
    }
    if(!next){*function=nullptr;return XR_ERROR_HANDLE_INVALID;}
    return next(instance,name,function);
}

XrResult create_next(const XrInstanceCreateInfo* info,const XrApiLayerCreateInfo* layerInfo,
                     const std::vector<const char*>& names,XrInstance* instance){
    XrInstanceCreateInfo modified=*info;
    modified.enabledExtensionCount=uint32_t(names.size());
    modified.enabledExtensionNames=names.empty()?nullptr:names.data();
    XrApiLayerCreateInfo chained=*layerInfo;
    chained.nextInfo=layerInfo->nextInfo->next;
    return layerInfo->nextInfo->nextCreateApiLayerInstance(&modified,&chained,instance);
}

XrResult XRAPI_CALL layer_create_instance(const XrInstanceCreateInfo* info,const XrApiLayerCreateInfo* layerInfo,XrInstance* instance){
    if(!info||!layerInfo||!instance||!layerInfo->nextInfo||std::strcmp(layerInfo->nextInfo->layerName,kLayerName)||
       !layerInfo->nextInfo->nextGetInstanceProcAddr||!layerInfo->nextInfo->nextCreateApiLayerInstance)
        return XR_ERROR_INITIALIZATION_FAILED;
    const PFN_xrGetInstanceProcAddr nextGetProc=layerInfo->nextInfo->nextGetInstanceProcAddr;
    std::vector<const char*> original(info->enabledExtensionNames,info->enabledExtensionNames+info->enabledExtensionCount);
    std::vector<const char*> names=original;
    native_xr::HandExtensions extensions;
    const bool target=target_application(*info);
    bool wanted=false;
    if(target){
        gx_hands::Settings settings;gx_hands::ParseReport report;
        const bool present=native_xr::read_hand_settings(native_xr::hand_settings_path(),settings,report);
        if(!present)settings=gx_hands::Settings();
        open_log(settings);
        log_instance_request(*info);
        PFN_xrEnumerateInstanceExtensionProperties enumerate=nullptr;
        load(nextGetProc,XR_NULL_HANDLE,"xrEnumerateInstanceExtensionProperties",enumerate);
        XrResult enumerateResult=XR_SUCCESS;
        const std::vector<XrExtensionProperties> available=native_xr::offered_extensions(enumerate,&enumerateResult);
        log_runtime_extensions(available,enumerateResult);
        const char* reason=bypass_reason(*info,present,settings);
        wanted=reason==nullptr;
        extensions=native_xr::choose_hand_extensions(available,wanted,names);
        if(wanted&&!extensions.tracking)reason="runtime_has_no_hand_tracking";
        if(reason)events.write(gx_hands::LOG_WARNING,-1,"LAYER_BYPASS",std::string("reason=")+reason);
        else events.write(gx_hands::LOG_INFO,-1,"LAYER_ENABLES_EXTENSIONS",name_list(names));
    }
    XrResult result=create_next(info,layerInfo,names,instance);
    if(target&&XR_FAILED(result))
        events.write(extensions.tracking?gx_hands::LOG_WARNING:gx_hands::LOG_ERROR,-1,"INSTANCE_CREATE_FAILED",
                     gx_hands::xr_result_text(result)+(extensions.tracking?" retry=without_hand_tracking":""));
    if(XR_FAILED(result)&&extensions.tracking){
        extensions=native_xr::HandExtensions();
        result=create_next(info,layerInfo,original,instance);
        if(XR_FAILED(result))events.write(gx_hands::LOG_ERROR,-1,"INSTANCE_CREATE_FAILED",gx_hands::xr_result_text(result));
        else events.write(gx_hands::LOG_WARNING,-1,"LAYER_BYPASS","reason=runtime_rejected_hand_tracking");
    }
    if(XR_FAILED(result))return result;
    auto state=std::make_unique<InstanceState>();
    state->instance=*instance;
    state->next.getProc=nextGetProc;
    state->extensions=extensions;
    state->logged=target;
    if(target){
        events.write(gx_hands::LOG_INFO,-1,"INSTANCE_CREATED",gx_hands::xr_result_text(result));
        load(nextGetProc,*instance,"xrGetInstanceProperties",state->next.getInstanceProperties);
        log_runtime(*state);
    }
    state->active=extensions.tracking&&load_next(*state)&&
        XR_SUCCEEDED(state->next.stringToPath(*instance,"/user/hand/left",&state->handPaths[0]))&&
        XR_SUCCEEDED(state->next.stringToPath(*instance,"/user/hand/right",&state->handPaths[1]));
    if(wanted)events.write(state->active?gx_hands::LOG_INFO:gx_hands::LOG_ERROR,-1,"LAYER_INSTANCE",
                           std::string("active=")+(state->active?"1":"0")+" data_source="+(extensions.dataSource?"1":"0"));
    if(target)logFile.flush();
    std::lock_guard<std::mutex> guard(lock);
    lastNextGetProc=nextGetProc;
    for(auto it=instances.begin();it!=instances.end();)if((*it)->instance==*instance)it=instances.erase(it);else ++it;
    instances.push_back(std::move(state));
    return result;
}

}

extern "C" __declspec(dllexport) XrResult XRAPI_CALL xrNegotiateLoaderApiLayerInterface(
    const XrNegotiateLoaderInfo* loaderInfo,const char* layerName,XrNegotiateApiLayerRequest* request){
    if(!loaderInfo||!request||!layerName||std::strcmp(layerName,kLayerName))return XR_ERROR_INITIALIZATION_FAILED;
    if(loaderInfo->structType!=XR_LOADER_INTERFACE_STRUCT_LOADER_INFO||loaderInfo->structVersion!=XR_LOADER_INFO_STRUCT_VERSION||
       loaderInfo->structSize!=sizeof(XrNegotiateLoaderInfo)||request->structType!=XR_LOADER_INTERFACE_STRUCT_API_LAYER_REQUEST||
       request->structVersion!=XR_API_LAYER_INFO_STRUCT_VERSION||request->structSize!=sizeof(XrNegotiateApiLayerRequest))
        return XR_ERROR_INITIALIZATION_FAILED;
    if(loaderInfo->minInterfaceVersion>XR_CURRENT_LOADER_API_LAYER_VERSION||loaderInfo->maxInterfaceVersion<XR_CURRENT_LOADER_API_LAYER_VERSION||
       loaderInfo->minApiVersion>XR_API_VERSION_1_0)
        return XR_ERROR_INITIALIZATION_FAILED;
    request->layerInterfaceVersion=XR_CURRENT_LOADER_API_LAYER_VERSION;
    request->layerApiVersion=loaderInfo->maxApiVersion<XR_CURRENT_API_VERSION?loaderInfo->maxApiVersion:XR_CURRENT_API_VERSION;
    negotiatedInterface=request->layerInterfaceVersion;
    negotiatedApi=request->layerApiVersion;
    request->getInstanceProcAddr=&layer_get_instance_proc_addr;
    request->createApiLayerInstance=&layer_create_instance;
    return XR_SUCCESS;
}
