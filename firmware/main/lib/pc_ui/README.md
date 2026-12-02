# pc_ui — 한글 터치 GUI (320x240 가로, 저항막 터치)

순수 로직 + `Renderer` 인터페이스. GPIO/Arduino/백라이트 코드 없음. 자세한 내용은 `docs/UI.md`.

- 진입점: `lib/pc_ui/src/pc_ui.h` (`pc::Ui`, `pc::TouchEvent`, `pc::UiHooks`), `pc_renderer.h`
- 글꼴 데이터: `assets/font_ko_data.h` (생성물, `python3 tools/ui/mkfont.py`) — `pc_font.cpp` 가 `../../../assets/` 상대 경로로 포함
- 문자열은 전부 `ui_strings.h` 표 한 곳 (글꼴 부분집합이 이 표에서 만들어짐)
- 호스트 전용: `pc_hostfb.h` (펌웨어에 포함하지 않음)
- 시험: `make -C test/ui` / 미리보기: `tools/ui/build_previews.sh`
