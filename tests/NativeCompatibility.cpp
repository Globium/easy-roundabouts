// Validate initialization against the actual installed binaries without
// executing game code, injecting into a process, or changing the files.
#include "../src/EasyRoundabouts.cpp"
#include <cassert>
#include <cstdio>

namespace {
std::vector<unsigned char> mapped;
size_t inlineHooks=0,importHooks=0;

void logCheck(const char*,...) {}
int readableCheck(const void* p,size_t) {return p!=nullptr;}
void** importSlot(void*,const char* dll,const char* name) {
    const auto* dos=reinterpret_cast<const IMAGE_DOS_HEADER*>(mapped.data());
    const auto* pe=reinterpret_cast<const IMAGE_NT_HEADERS64*>(mapped.data()+dos->e_lfanew);
    const auto directory=pe->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_IMPORT];
    const auto* descriptor=reinterpret_cast<const IMAGE_IMPORT_DESCRIPTOR*>(mapped.data()+directory.VirtualAddress);
    for (;descriptor->Name;++descriptor) {
        if (_stricmp(reinterpret_cast<const char*>(mapped.data()+descriptor->Name),dll)) continue;
        const auto* lookup=reinterpret_cast<const IMAGE_THUNK_DATA64*>(mapped.data()+descriptor->OriginalFirstThunk);
        auto* slots=reinterpret_cast<IMAGE_THUNK_DATA64*>(mapped.data()+descriptor->FirstThunk);
        for (size_t i=0;lookup[i].u1.AddressOfData;++i) {
            if (IMAGE_SNAP_BY_ORDINAL64(lookup[i].u1.Ordinal)) continue;
            const auto* entry=reinterpret_cast<const IMAGE_IMPORT_BY_NAME*>(mapped.data()+lookup[i].u1.AddressOfData);
            if (!std::strcmp(entry->Name,name))return reinterpret_cast<void**>(&slots[i].u1.Function);
        }
    }
    return nullptr;
}
int patchImport(void* module,const char* dll,const char* name,void* detour,void** original,const char*) {
    auto** slot=importSlot(module,dll,name);
    if (!slot || !*slot)return 0;
    *original=*slot;*slot=detour;++importHooks;return 1;
}
int inlineCheck(void* target,void*,void** original,const unsigned char* expect,size_t count,const char*) {
    assert(count>=14 && std::memcmp(target,expect,count)==0);
    *original=target;++inlineHooks;return 1;
}
}

int main(int argc,char** argv) {
    if (argc!=2) {std::fputs("Pass the installed game directory.\n",stderr);return 2;}
    const std::string directory=argv[1];
    FILE* file=std::fopen((directory+"\\SOVIET64.exe").c_str(),"rb");
    assert(file);
    std::fseek(file,0,SEEK_END);const auto length=std::ftell(file);std::rewind(file);
    assert(length>0);
    std::vector<unsigned char> raw(static_cast<size_t>(length));
    assert(std::fread(raw.data(),1,raw.size(),file)==raw.size());std::fclose(file);
    const auto* dos=reinterpret_cast<const IMAGE_DOS_HEADER*>(raw.data());
    assert(dos->e_magic==IMAGE_DOS_SIGNATURE && dos->e_lfanew>0);
    const auto* pe=reinterpret_cast<const IMAGE_NT_HEADERS64*>(raw.data()+dos->e_lfanew);
    assert(pe->Signature==IMAGE_NT_SIGNATURE);
    mapped.resize(pe->OptionalHeader.SizeOfImage);
    std::memcpy(mapped.data(),raw.data(),pe->OptionalHeader.SizeOfHeaders);
    const auto* section=IMAGE_FIRST_SECTION(pe);
    for (size_t i=0;i<pe->FileHeader.NumberOfSections;++i) {
        assert(size_t(section[i].PointerToRawData)+section[i].SizeOfRawData<=raw.size());
        assert(size_t(section[i].VirtualAddress)+section[i].SizeOfRawData<=mapped.size());
        std::memcpy(mapped.data()+section[i].VirtualAddress,raw.data()+section[i].PointerToRawData,section[i].SizeOfRawData);
    }
    const auto engine=LoadLibraryExA((directory+"\\C3DDLL64.dll").c_str(),nullptr,DONT_RESOLVE_DLL_REFERENCES);
    assert(engine);
    TsmHost api{};
    api.apiVersion=TSM_API_VERSION;api.structSize=sizeof(api);api.exeModule=mapped.data();
    api.exeBase=mapped.data();api.exeSize=mapped.size();api.engineModule=engine;
    api.log=logCheck;api.findIatSlot=importSlot;api.patchIat=patchImport;
    api.installInlineHook=inlineCheck;api.readablePtr=readableCheck;
    TsmPluginInfo info{};
    assert(TsmPluginInit(&api,&info)==0);
    assert(terrainHeight && terrainSize && terrainResolution && nativeDrawLine);
    assert(renderCamera && cameraPosition && cameraLookAt && cameraUp);
    assert(previewContextSlot && previewBackbufferSlot);
    assert(reinterpret_cast<unsigned char*>(previewContextSlot)==reinterpret_cast<unsigned char*>(engine)+0x1d86c8);
    assert(reinterpret_cast<unsigned char*>(previewBackbufferSlot)==reinterpret_cast<unsigned char*>(engine)+0x1d8770);
    assert(buildingTypeCount && buildingFragmentCount && buildingType && buildingFragment);
    assert(TsmPluginStart()==0);
    installFootpathHookOnce();
    assert(nativeRoadTool && nativeRailTool && nativeFootpathTool);
    assert(nativeCenterCurve && nativeJunctionPolygon && previousRefresh && nativeEndPanelDraw);
    assert(inlineHooks==5 && importHooks==4);
    auto* mappedPe=reinterpret_cast<IMAGE_NT_HEADERS64*>(mapped.data()+dos->e_lfanew);
    mappedPe->FileHeader.TimeDateStamp^=1;
    assert(TsmPluginInit(&api,&info)!=0);
    mappedPe->FileHeader.TimeDateStamp^=1;
    mapped[roadToolRva]^=1;
    assert(TsmPluginInit(&api,&info)!=0);
    mapped[roadToolRva]^=1;
    FreeLibrary(engine);
    std::puts("Actual game binary: PE guard, native signatures, game imports, engine exports, all five inline hooks, four import hooks and incompatible-build rejection passed. No game code executed.");
}
