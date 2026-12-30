#pragma once

struct GLFWwindow;

// Client-side window controls also work when the compositor supplies no title bar.
// Only this strip handles raw GLFW input; application content keeps its modal guards.
class WindowControls {
public:
  bool draw(GLFWwindow *window);  // true requests the normal unsaved-changes-aware close path
  void reset() { pressed_ = false; drag_ = false; button_ = -1; }

private:
  bool pressed_ = false;
  bool drag_ = false;
  int button_ = -1;
  double mouse_start_[2] = {};
  int window_start_[2] = {};
};
