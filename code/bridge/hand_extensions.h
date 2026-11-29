#pragma once
#include "hand_settings.h"
#include <windows.h>
#include <openxr/openxr.h>
#include <string>
#include <vector>
#include <cstring>

namespace native_xr {

struct HandExtensions {
    bool tracking=false;
    bool dataSource=false;
};

inline std::wstring hand_settings_path(){
    wchar_t settings[MAX_PATH]={};
    const DWORD n=GetEnvironmentVariableW(L"GTAVXR_VR_SETTINGS",settings,MAX_PATH);
    if(n&&n<MAX_PATH){
        const std::wstring path(settings);
        const size_t slash=path.find_last_of(L"/\\");
        if(slash!=std::wstring::npos)return path.substr(0,slash+1)+L"hand-tracking.ini";
    }
    HMODULE self=nullptr;wchar_t module[MAX_PATH]={};
    if(GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                          reinterpret_cast<LPCWSTR>(&hand_settings_path),&self)&&
       GetModuleFileNameW(self,module,MAX_PATH)<MAX_PATH){
        const std::wstring path(module);
        const size_t slash=path.find_last_of(L"/\\");
        if(slash!=std::wstring::npos)return path.substr(0,slash+1)+L"hand-tracking.ini";
    }
    return L"hand-tracking.ini";
}

inline bool hand_settings_stamp(const std::wstring& path,FILETIME& stamp){
    WIN32_FILE_ATTRIBUTE_DATA data{};
    if(!GetFileAttributesExW(path.c_str(),GetFileExInfoStandard,&data))return false;
    stamp=data.ftLastWriteTime;
    return true;
}

inline bool read_hand_settings(const std::wstring& path,gx_hands::Settings& settings,gx_hands::ParseReport& report){
    settings=gx_hands::Settings();report=gx_hands::ParseReport();
    const HANDLE file=CreateFileW(path.c_str(),GENERIC_READ,FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,nullptr,
                                  OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,nullptr);
    if(file==INVALID_HANDLE_VALUE)return false;
    std::string text;
    char buffer[4096];DWORD read=0;
    while(text.size()<65536&&ReadFile(file,buffer,sizeof(buffer),&read,nullptr)&&read)text.append(buffer,read);
    CloseHandle(file);
    report=gx_hands::parse_settings(text,settings);
    return true;
}

inline bool runtime_has_extension(const std::vector<XrExtensionProperties>& available,const char* name){
    for(const auto& e:available)if(!strcmp(e.extensionName,name))return true;
    return false;
}

inline HandExtensions choose_hand_extensions(PFN_xrEnumerateInstanceExtensionProperties enumerate,bool wanted,
                                             std::vector<const char*>& names){
    HandExtensions chosen;
    if(!wanted||!enumerate)return chosen;
    uint32_t count=0;
    if(XR_FAILED(enumerate(nullptr,0,&count,nullptr))||!count||count>1024)return chosen;
    std::vector<XrExtensionProperties> available(count,{XR_TYPE_EXTENSION_PROPERTIES});
    if(XR_FAILED(enumerate(nullptr,count,&count,available.data())))return chosen;
    available.resize(count);
    if(!runtime_has_extension(available,XR_EXT_HAND_TRACKING_EXTENSION_NAME))return chosen;
    chosen.tracking=true;
    names.push_back(XR_EXT_HAND_TRACKING_EXTENSION_NAME);
    if(runtime_has_extension(available,XR_EXT_HAND_TRACKING_DATA_SOURCE_EXTENSION_NAME)){
        chosen.dataSource=true;
        names.push_back(XR_EXT_HAND_TRACKING_DATA_SOURCE_EXTENSION_NAME);
    }
    return chosen;
}

inline bool hand_tracking_requested(){
    gx_hands::Settings settings;gx_hands::ParseReport report;
    return read_hand_settings(hand_settings_path(),settings,report)&&settings.enabled;
}

}
