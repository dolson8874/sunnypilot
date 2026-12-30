#include "tools/cabana/ui/windowcontrols.h"

#include <algorithm>
#include <cmath>

#include <GLFW/glfw3.h>
#include "imgui.h"
#include "imgui_internal.h"

bool WindowControls::draw(GLFWwindow *window) {
  if (glfwGetPlatform() == GLFW_PLATFORM_WAYLAND) {
    reset();
    return false;  // native compositor decorations own movement on Wayland
  }
  ImGuiViewport *viewport = ImGui::GetMainViewport();
  const float height = std::max(30.0f, ImGui::GetFrameHeight());
  const ImGuiWindowFlags flags = ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoInputs;
  ImGui::BeginViewportSideBar("##cabana_window_controls", viewport, ImGuiDir_Up, height, flags);
  const ImVec2 pos = ImGui::GetWindowPos();
  const float width = ImGui::GetWindowWidth();
  const float button_width = height * 1.4f;
  const float buttons_x = width - button_width * 3;
  ImDrawList *draw = ImGui::GetWindowDrawList();
  draw->AddRectFilled(pos, ImVec2(pos.x + width, pos.y + height), ImGui::GetColorU32(ImGuiCol_TitleBgActive));
  const ImVec2 text_size = ImGui::CalcTextSize("Cabana");
  draw->AddText(ImVec2(pos.x + 10, pos.y + (height - text_size.y) / 2), ImGui::GetColorU32(ImGuiCol_Text), "Cabana");

  double x = 0, y = 0;
  glfwGetCursorPos(window, &x, &y);
  const bool hovered = glfwGetWindowAttrib(window, GLFW_HOVERED) && x >= 0 && x < width && y >= 0 && y < height;
  const bool down = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  const int hovered_button = hovered && x >= buttons_x ? std::min(2, int((x - buttons_x) / button_width)) : -1;
  const ImU32 foreground = ImGui::GetColorU32(ImGuiCol_Text);
  for (int i = 0; i < 3; ++i) {
    const float left = pos.x + buttons_x + i * button_width;
    if (hovered_button == i) {
      draw->AddRectFilled(ImVec2(left, pos.y), ImVec2(left + button_width, pos.y + height),
                          ImGui::GetColorU32(down ? ImGuiCol_ButtonActive : ImGuiCol_ButtonHovered));
    }
    const float cx = left + button_width / 2, cy = pos.y + height / 2;
    if (i == 0) {
      draw->AddLine(ImVec2(cx - 5, cy + 3), ImVec2(cx + 5, cy + 3), foreground, 1.5f);
    } else if (i == 1) {
      draw->AddRect(ImVec2(cx - 5, cy - 5), ImVec2(cx + 5, cy + 5), foreground, 0, 0, 1.5f);
    } else {
      draw->AddLine(ImVec2(cx - 5, cy - 5), ImVec2(cx + 5, cy + 5), foreground, 1.5f);
      draw->AddLine(ImVec2(cx - 5, cy + 5), ImVec2(cx + 5, cy - 5), foreground, 1.5f);
    }
  }
  ImGui::End();

  int window_x = 0, window_y = 0;
  glfwGetWindowPos(window, &window_x, &window_y);
  const double global_x = window_x + x, global_y = window_y + y;
  if (down && !pressed_) {
    button_ = hovered_button;
    drag_ = hovered && button_ == -1;
    mouse_start_[0] = global_x;
    mouse_start_[1] = global_y;
    window_start_[0] = window_x;
    window_start_[1] = window_y;
  }
  if (down && drag_) {
    const double dx = global_x - mouse_start_[0], dy = global_y - mouse_start_[1];
    if (std::abs(dx) + std::abs(dy) >= 3) {
      if (glfwGetWindowAttrib(window, GLFW_MAXIMIZED)) {
        int old_width = 0, old_height = 0, restored_width = 0, restored_height = 0;
        glfwGetWindowSize(window, &old_width, &old_height);
        glfwRestoreWindow(window);
        glfwGetWindowSize(window, &restored_width, &restored_height);
        const double fraction = old_width > 0 ? std::clamp(x / old_width, 0.0, 1.0) : 0.5;
        window_start_[0] = int(std::lround(global_x - restored_width * fraction - dx));
        window_start_[1] = int(std::lround(global_y - height / 2 - dy));
      }
      glfwSetWindowPos(window, window_start_[0] + int(std::lround(dx)), window_start_[1] + int(std::lround(dy)));
    }
  }
  bool close_requested = false;
  if (!down && pressed_) {
    if (button_ >= 0 && hovered_button == button_) {
      if (button_ == 0) glfwIconifyWindow(window);
      if (button_ == 1) {
        glfwGetWindowAttrib(window, GLFW_MAXIMIZED) ? glfwRestoreWindow(window) : glfwMaximizeWindow(window);
      }
      close_requested = button_ == 2;
    }
    drag_ = false;
    button_ = -1;
  }
  pressed_ = down;
  return close_requested;
}
