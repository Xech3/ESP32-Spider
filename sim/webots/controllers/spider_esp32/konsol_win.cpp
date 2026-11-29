// Spideresp: "Seri Monitor" konsol penceresi (Windows). Arduino basliklarindan ayri
// derlenir, cunku windows.h ile Arduino makrolari (INPUT, OUTPUT...) cakisir.
#include <windows.h>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

static HANDLE g_out = INVALID_HANDLE_VALUE;
static std::mutex g_mtx;
static std::string g_gelen;          // klavyeden gelen, henuz okunmamis karakterler

static void okuma_dongusu() {
  HANDLE in = CreateFileA("CONIN$", GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                          nullptr, OPEN_EXISTING, 0, nullptr);
  if (in == INVALID_HANDLE_VALUE) return;
  char buf[512];
  DWORD n = 0;
  while (ReadConsoleA(in, buf, sizeof buf, &n, nullptr) && n > 0) {
    std::lock_guard<std::mutex> l(g_mtx);
    for (DWORD i = 0; i < n; i++)
      if (buf[i] != '\r') g_gelen += buf[i];
  }
}

extern "C" void konsol_ac(const char *baslik) {
  // Webots kontrolcuyu gizli bir konsolla baslatiyor; ondan ayrilip yeni, gorunur bir pencere ac
  FreeConsole();
  if (!AllocConsole()) return;
  SetConsoleTitleA(baslik);
  if (HWND w = GetConsoleWindow()) {
    ShowWindow(w, SW_SHOWNORMAL);
    SetForegroundWindow(w);
  }
  SetConsoleOutputCP(65001);
  g_out = CreateFileA("CONOUT$", GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                      nullptr, OPEN_EXISTING, 0, nullptr);
  std::thread(okuma_dongusu).detach();
}

extern "C" void konsol_yaz(const char *s) {
  if (g_out == INVALID_HANDLE_VALUE) return;
  DWORD w = 0;
  WriteConsoleA(g_out, s, (DWORD)strlen(s), &w, nullptr);
}

// Gelen karakterleri al (en fazla max adet). Dondurulen: alinan sayi.
extern "C" int konsol_al(char *hedef, int max) {
  std::lock_guard<std::mutex> l(g_mtx);
  int n = (int)g_gelen.size() < max ? (int)g_gelen.size() : max;
  memcpy(hedef, g_gelen.data(), n);
  g_gelen.erase(0, n);
  return n;
}
