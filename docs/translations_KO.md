[English](translations.md) · 한국어

# 읽는 사람의 언어로 보이는 글

소스에는 영어를 쓴다. 사람이 화면에서 읽는 글은 저장소마다 하나인 표를 거쳐 한국어로도 보인다. 프로그램은 켜질 때 언어를 고른다. systemd가 켠 로봇에는 `LANG`이 없어서 영어로 찍는다.

```mermaid
flowchart LR
  T["저장소마다<br/>lang/ko.json"] -- "srf_engine_translations()" --> A["프로그램"]
  L["--lang, 없으면 앱이 기억한 것,<br/>없으면 LC_ALL · LC_MESSAGES · LANG"] --> A
  A -- "tr()" --> S["터미널 · 화면<br/>한국어나 영어"]
  A --> R["rosout · 녹화 · 서비스의 답<br/>늘 영어"]
```

## 글 쓰기

```cpp
#include "srf_engine/util/i18n.hpp"
using namespace srf_engine::i18n;

int main(int argc, char** argv) {
  set_language(choose_language());                       // 처음에 한 번. 부르지 않으면 모두 영어다

  std::printf(tr("Files: %d\n"), count);                 // 옮긴 형식
  std::string line = text("Files: %d", count);           // 값까지 넣은 글
  button.setText(tr("Resume", "playback"));              // 자리에 따라 다른 낱말
  logger().info("battery %.1f V", volts);                // 할 일이 없다: 콘솔은 옮긴 글, rosout은 영어
  throw Error("cannot open: %s", path.c_str());          // what()은 영어, 화면에는 local_message(error)
}
```

저장소의 `lang/ko.json`:

```json
{
  "Files: %d": "파일: %d개",
  "playback|Resume": "이어서 재생",
  "cannot open: %s": "열 수 없다: %s"
}
```

그리고 CMakeLists.txt에서 라이브러리 다음에 한 줄: `srf_engine_translations(my_library)`. 그 라이브러리를 쓰는 앱은 아무것도 하지 않아도 글이 따라온다.

- `printf(tr("…"), …)`와 `text("…", …)`의 값은 지금처럼 컴파일러가 확인한다. 번역에서는 `%2$s`로 차례를 바꿀 수 있다. 받는 값이 다른 번역은 쓰지 않고 영어를 보인다.
- `constexpr` 표에 두는 글은 그 자리에 `tr_later("…")`, 보일 때 `tr(row.text)`로 쓴다.
- 게이트웨이처럼 사람마다 다른 언어로 답하는 곳은 답을 만드는 동안 `InLanguage in("ko");`를 둔다. 그것이 사라질 때까지 이 스레드는 그 언어를 쓴다.
- `throw Error(…)`는 `std::runtime_error`다. 다른 타입은 `throw ErrorOf<std::invalid_argument>("…%s", …)`로 던진다. 그 타입을 잡던 곳은 그대로 잡는다.
- 글을 찾을 때 잠그지 않는다. 로그 한 줄은 영어면 전과 같고, 한국어면 0.3 µs쯤 더 걸린다(PC에서 재어 0.45 → 0.78 µs).

## 뷰어 플러그인

표는 똑같이 `lang/ko.json`이고, 모든 저장소의 글은 뷰어가 모은다.

| 뷰어 | 글 | 탭 · 패널의 제목 |
|---|---|---|
| 웹 | `import { tr } from '../i18n.js'` 뒤에 `tr('Files: %s', count)`. 웹 뷰어의 컴포넌트(`artifacts/web/src`)에서는 `t('Files', '파일')`: 두 언어를 나란히 적고 표에는 넣지 않는다 | `tr('…')`. `addView`에는 언어가 바뀌어도 같은 `id`를 준다 |
| Qt | `QObject::tr("Files: %1").arg(count)` | `tr_later("…")`, 뷰어가 옮긴다 |
| 터미널 | `tr("…")`, `text("…", …)` | `tr("…")` |

웹 화면의 언어는 `?lang=`이 먼저이고, 없으면 브라우저의 언어다.

## 옮기지 않는 것

치거나 찾는 이름(토픽, 노드, 서비스, 파라미터, 옵션, 파일, 앱, 단위), ROS의 낱말(topic, node, frame, scan, odom, TF, costmap, QoS), 스크립트가 읽는 표의 머리와 값, 그리고 프로그램 밖으로 나가거나 남는 모든 것(rosout, 녹화, 서비스의 답)이다.

## 한국어의 말투

읽는 사람에게 시키는 말은 "-하세요", 나머지는 "-다"로 끝낸다. 단추와 상태는 짧은 이름꼴로 쓴다. 화면에서는 App을 "앱"이라고 쓴다. 값은 쌍점 뒤에 두어 조사가 값에 따라 달라지지 않게 한다.

## 검사

```bash
python3 srf-engine/tools/check_translations.py my_repo [other_repo ...]
```

번역이 없는 글, 아무도 안 쓰는 번역, 다른 자리표, 소스에 남은 한국어, 다른 저장소에서 다르게 옮긴 같은 영어를 보인다.
