// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Memory panel as an OS window of its own (issue #664): it can sit on a second screen. Unlike the video pop-out (popout.cpp, a bare draw
// list) the panel is interactive, so the window gets an ImGui context of its own that shares the main context's font atlas; the GLFW back end
// routes this window's mouse and keys to that context, and the picture goes to the window's surface like the pop-out's. Where it was and
// whether it is out are kept in the settings (memWin, see ui/window_place.h); a monitor unplugged since brings it back to the first screen.
#include "../app.h"
#include "window_place.h"

namespace {

winplace::Place gPlace;
bool gLoaded = false;
GLFWwindow* gWin = nullptr;
gfx::Surface* gSurf = nullptr;
ImGuiContext* gCtx = nullptr;
ImDrawData* gDd = nullptr;

void load() {
    if (gLoaded) return;
    gLoaded = true;
    gPlace = winplace::parse(plat::prefs().getS("memWin", ""));
}

void save() {
    plat::prefs().setS("memWin", winplace::write(gPlace));
    plat::prefs().flush();
}

void saveGeometry() {
    if (!gWin) return;
    int x = gPlace.r.x, y = gPlace.r.y, w = 0, h = 0;
    if (!gWayland) { glfwGetWindowPos(gWin, &x, &y); gPlace.placed = true; }   // (Wayland: the compositor places windows)
    glfwGetWindowSize(gWin, &w, &h);
    if (w > 0 && h > 0) gPlace.r = winplace::Rect{x, y, w, h};
    save();
}

void closeWindow() {
    if (!gWin) return;
    saveGeometry();
    ImGuiContext* main = ImGui::GetCurrentContext();
    if (gCtx) { ImGui::SetCurrentContext(gCtx); ImGui_ImplGlfw_Shutdown(); ImGui::SetCurrentContext(main); ImGui::DestroyContext(gCtx); gCtx = nullptr; }
    delete gSurf; gSurf = nullptr;
    glfwDestroyWindow(gWin); gWin = nullptr;
    gDd = nullptr;
}

bool openWindow() {
    const float s = gUi;
    glfwDefaultWindowHints();
    gfx::windowHints();
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);   // placed first, then shown
    glfwWindowHint(GLFW_RESIZABLE, GLFW_TRUE);
    std::vector<winplace::Rect> mons;
    for (GLFWmonitor* m : monitors()) {
        winplace::Rect r;
        glfwGetMonitorWorkarea(m, &r.x, &r.y, &r.w, &r.h);
        if (r.w > 0 && r.h > 0) mons.push_back(r);
    }
    if (GLFWmonitor* pm = primaryMonitor()) {   // the primary monitor first: the fallback place
        winplace::Rect r;
        glfwGetMonitorWorkarea(pm, &r.x, &r.y, &r.w, &r.h);
        auto it = std::find_if(mons.begin(), mons.end(), [&](const winplace::Rect& q) { return q.x == r.x && q.y == r.y && q.w == r.w && q.h == r.h; });
        if (it != mons.end()) std::iter_swap(mons.begin(), it);
    }
    const winplace::Rect r = winplace::restore(gPlace, gWayland ? std::vector<winplace::Rect>() : mons, (int)(720 * s), (int)(460 * s));
    gWin = glfwCreateWindow(r.w, r.h, "OnAir - Memory", nullptr, gGfx->shareWindow());
    glfwDefaultWindowHints();
    if (!gWin) return false;
    glfwSetWindowSizeLimits(gWin, winplace::kMinW, winplace::kMinH, GLFW_DONT_CARE, GLFW_DONT_CARE);
    if (!gWayland) glfwSetWindowPos(gWin, r.x, r.y);
    gSurf = gGfx->createSurface(gWin);
    if (!gSurf) { glfwDestroyWindow(gWin); gWin = nullptr; return false; }

    ImGuiContext* main = ImGui::GetCurrentContext();
    gCtx = ImGui::CreateContext(ImGui::GetIO().Fonts);
    ImGuiIO& m = ImGui::GetIO();
    ImGui::SetCurrentContext(gCtx);
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr; io.LogFilename = nullptr;
    io.ConfigFlags = m.ConfigFlags;
    io.BackendFlags |= m.BackendFlags & (ImGuiBackendFlags_RendererHasTextures | ImGuiBackendFlags_RendererHasVtxOffset);
    io.FontDefault = m.FontDefault;
    ImGui_ImplGlfw_InitForOther(gWin, true);
    ImGui::SetCurrentContext(main);
    glfwShowWindow(gWin);
    return true;
}

}  // namespace

bool memoryInOwnWindow() {
    load();
    return gPlace.out && !gNoOsWindows;
}

void memorySetOwnWindow(bool out) {
    load();
    if (gPlace.out == out) return;
    gPlace.out = out;
    save();
}

bool ownWindowShown() { return gWin && glfwGetWindowAttrib(gWin, GLFW_VISIBLE) && !glfwGetWindowAttrib(gWin, GLFW_ICONIFIED); }

void ownWindowFrame(App& a) {
    if (gNoOsWindows) return;
    load();
    if (gWin && glfwWindowShouldClose(gWin)) { gPlace.out = false; closeWindow(); save(); return; }   // its close button: back into the main window
    const bool want = gPlace.out && a.memoryOpen;
    if (!want) { closeWindow(); return; }
    if (!gWin && !openWindow()) { gPlace.out = false; save(); a.engine.log("could not open the Memory window"); return; }

    int ww = 0, wh = 0, fw = 0, fh = 0;
    glfwGetWindowSize(gWin, &ww, &wh);
    glfwGetFramebufferSize(gWin, &fw, &fh);
    gDd = nullptr;
    if (ww <= 0 || wh <= 0 || fw <= 0 || fh <= 0 || glfwGetWindowAttrib(gWin, GLFW_ICONIFIED)) return;

    ImGuiContext* main = ImGui::GetCurrentContext();
    ImGuiPlatformIO& mainPio = ImGui::GetPlatformIO();
    const ImGuiStyle mainStyle = ImGui::GetStyle();
    ImGui::SetCurrentContext(gCtx);
    ImGui::GetStyle() = mainStyle;   // the main window's scale and colours, every frame
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
    if (ImGui::Begin("##memown", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus)) {
        if (ImGui::SmallButton(tr("Dock back"))) { gPlace.out = false; save(); }
        ImGui::Separator();
        memoryPanelBody(a);
    }
    ImGui::End();
    ImGui::Render();
    gDd = ImGui::GetDrawData();
    if (gDd) gDd->Textures = &mainPio.Textures;   // the textures are the main context's (one shared atlas)
    ImGui::SetCurrentContext(main);
}

void ownWindowPresent() {
    if (!gWin || !gSurf || !gDd) return;
    int fw = 0, fh = 0;
    glfwGetFramebufferSize(gWin, &fw, &fh);
    gSurf->present(gDd, fw, fh);
}

void ownWindowShutdown() { closeWindow(); }
