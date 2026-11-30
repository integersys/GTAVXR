#pragma once
#include <openxr/openxr.h>
#include <openxr/openxr_reflection.h>
#include <string>

namespace gx_hands {

struct XrResultName {
    XrResult value;
    const char* name;
};

struct XrStateName {
    XrSessionState value;
    const char* name;
};

#define GX_XR_RESULT_ENTRY(name,value) {name,#name},
#define GX_XR_STATE_ENTRY(name,value) {name,#name},

inline const char* xr_result_name(XrResult result){
    static const XrResultName table[]={XR_LIST_ENUM_XrResult(GX_XR_RESULT_ENTRY)};
    for(const auto& entry:table)if(entry.value==result)return entry.name;
    return "XR_UNKNOWN_RESULT";
}

inline const char* xr_session_state_name(XrSessionState state){
    static const XrStateName table[]={XR_LIST_ENUM_XrSessionState(GX_XR_STATE_ENTRY)};
    for(const auto& entry:table)if(entry.value==state)return entry.name;
    return "XR_SESSION_STATE_UNKNOWN";
}

#undef GX_XR_RESULT_ENTRY
#undef GX_XR_STATE_ENTRY

inline const char* xr_result_meaning(XrResult result){
    switch(result){
    case XR_ERROR_FEATURE_UNSUPPORTED:return "the runtime or device does not support this feature";
    case XR_ERROR_EXTENSION_NOT_PRESENT:return "the runtime does not offer this extension";
    case XR_ERROR_FUNCTION_UNSUPPORTED:return "the runtime does not provide this function";
    case XR_ERROR_VALIDATION_FAILURE:return "the runtime rejected the parameters";
    case XR_ERROR_RUNTIME_FAILURE:return "internal runtime failure";
    case XR_ERROR_RUNTIME_UNAVAILABLE:return "no openxr runtime is available";
    case XR_ERROR_INITIALIZATION_FAILED:return "initialization failed";
    case XR_ERROR_HANDLE_INVALID:return "the handle is not valid";
    case XR_ERROR_INSTANCE_LOST:return "the runtime lost the instance";
    case XR_ERROR_SESSION_LOST:return "the runtime lost the session";
    case XR_ERROR_SESSION_NOT_RUNNING:return "the session is not running";
    case XR_ERROR_LIMIT_REACHED:return "the runtime reached a resource limit";
    case XR_ERROR_OUT_OF_MEMORY:return "the runtime is out of memory";
    case XR_ERROR_SYSTEM_INVALID:return "the system id is not valid";
    case XR_ERROR_FORM_FACTOR_UNAVAILABLE:return "the headset is not connected";
    case XR_ERROR_API_LAYER_NOT_PRESENT:return "a requested api layer is missing";
    case XR_ERROR_PATH_UNSUPPORTED:return "the path is not supported";
    default:return "";
    }
}

inline std::string xr_result_text(XrResult result){
    std::string text=std::string("result=")+xr_result_name(result)+"("+std::to_string(int(result))+")";
    const char* meaning=xr_result_meaning(result);
    if(*meaning){text+=" meaning=\"";text+=meaning;text+='"';}
    return text;
}

inline std::string xr_version_text(XrVersion version){
    return std::to_string(XR_VERSION_MAJOR(version))+"."+std::to_string(XR_VERSION_MINOR(version))+"."+
        std::to_string(XR_VERSION_PATCH(version));
}

}
