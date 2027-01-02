[English](translations.md) · 한국어

# 읽는 사람의 언어로 보이는 글

소스에는 키를 쓴다. 글은 저장소마다 `configs/lang/`에 언어 하나에 YAML 파일 하나로 두고, 터미널 · Qt 뷰어 · 웹 뷰어가 모두 그것을 읽는다. 프로그램은 켜질 때 언어를 고르고, 도중에 바꿀 수도 있다. systemd가 켠 로봇에는 `LANG`이 없어서 영어로 찍는다.

```mermaid
flowchart LR
  T["뷰어 플러그인의<br/>configs/lang/*.yaml"] -- "host.add_lang(폴더)" --> A["프로그램"]
  P["프로젝트의<br/>configs/lang/*.yaml"] -- "app.yaml의 lang:" --> A
  B["화면 없는 라이브러리의<br/>configs/lang/*.yaml"] -- "실행 파일에 넣음" --> A
  L["--lang, 없으면 앱이 기억한 것,<br/>없으면 LC_ALL · LC_MESSAGES · LANG"] --> A
  A -- "tr()" --> S["터미널 · 화면<br/>읽는 사람의 언어"]
  A --> R["로그 · rosout · 녹화 · 서비스의 답<br/>늘 영어"]
```

## 글 쓰기

```cpp
#include "srf_engine/util/i18n/in_language.hpp"
using namespace srf_engine::i18n;

int main(int argc, char** argv) {
  set_language(choose_language());                       // 처음에. 부르지 않으면 모두 영어다. 나중에 또 부르면 그 뒤의 tr()부터 그 언어다

  std::string line = text("my_repo.files.found", count); // 값까지 넣은 글
  button.setText(tr("my_repo.player.resume"));           // 값이 없는 글
  logger().info("battery %.1f V", volts);                // 할 일이 없다: 로그는 콘솔에서도 영어다
  throw Error("my_repo.files.cannot_open", path);        // what()은 영어, 화면에는 local_message(error)
}
```

저장소의 파일들이다. 파일 이름이 언어라서, 새 언어는 파일 하나를 더 두면 된다(`ja.yaml`):

```yaml
# configs/lang/default.yaml   영어 원문. 어느 언어에 빠진 글은 여기 것이 나온다
translation:
  "my_repo.files.found": "Files: %d"
  "my_repo.files.cannot_open": "cannot open: %s"
  "my_repo.player.resume": "Resume"
```

```yaml
# configs/lang/en.yaml
extends: ./default.yaml
```

```yaml
# configs/lang/ko.yaml
extends: ./default.yaml
translation:
  "my_repo.files.found": "파일: %d개"
  "my_repo.files.cannot_open": "열 수 없다: %s"
  "my_repo.player.resume": "이어서 재생"
```

프로그램이 글을 받는 길:

| 누구의 글 | 어떻게 |
|---|---|
| 프로젝트 | `app.yaml`에 `lang: ./lang`, App을 만드는 곳에서 `options.lang = config.lang();`(`packages`와 같다). CMake에는 아무것도 적지 않는다 |
| 뷰어 플러그인 | 플러그인이 맨 먼저 제 폴더를 건넨다: 웹은 `configure()`, Qt는 `initialize()`에서 `host.add_lang(MY_REPO_LANG)`, 터미널은 `install()`에서 `app.add_lang(MY_REPO_LANG)`. 플러그인을 등록하는 쪽은 할 일이 없다 |
| 화면 없이도 말하는 라이브러리(로봇, 명령줄) | CMakeLists.txt의 `srf_engine_translations(my_library)`가 실행 파일에 넣는다. 그래서 프로그램만 있는 기계에서도 오류를 읽을 수 있다 |

모두 `i18n::add_folder(폴더)`(`util/i18n/table.hpp`)로 모인다. 도는 중에 폴더를 읽으므로, 글을 고치면 다시 켜기만 하면 되고 빌드는 필요 없다. 같은 키가 두 폴더에 있으면 나중 것이 이긴다. 그래서 프로젝트가 라이브러리의 글을 바꾸거나 언어를 더할 수 있다. 글이 없는 언어를 고르면 영어가 나오고, 그 언어의 폴더가 나중에 들어오면 그때부터 그 언어다.

- 키는 `<저장소>.<자리>.<무엇>`이다. 한 프로그램에서 모든 저장소의 표가 하나로 합쳐지므로 저장소 이름이 앞에 온다.
- 글 하나는 큰따옴표로 한 줄에 쓴다. 번역에서는 `%2$s`로 값의 차례를 바꿀 수 있다. 받는 값이 다른 번역은 쓰지 않고 영어를 보인다.
- 값은 제 타입대로 찍힌다. 그래서 `%d`가 모든 정수를 찍고, 글자가 틀려도 메모리를 잘못 읽지 않는다. 컴파일러는 이제 글을 모르므로 `tools/check_translations.py`가 빌드의 시험으로 값의 개수를 센다. `printf(tr("키"), 값)`은 컴파일러가 경고한다. `text("키", 값)`을 쓴다.
- `constexpr` 표에 두는 글은 그 자리에 `tr_later("키")`, 보일 때 `tr(row.text)`로 쓴다.
- 다른 App에 보내거나 이름으로도 쓰는 글은 `english("키")`로 보낸다. `tr(글)`은 영어 원문으로도 번역을 찾는다. 값이 있는 글은 `english("키") + ": " + 이름`으로 보내고, 보이는 곳에서 `received(받은 글)`이 조각마다 옮긴다(조각은 `: `, ` (`, `)`, ` → `, ` / `, 줄바꿈에서 끝난다).
- 게이트웨이처럼 사람마다 다른 언어로 답하는 곳은 답을 만드는 동안 `InLanguage in("ko");`를 둔다. 그것이 사라질 때까지 이 스레드는 그 언어를 쓴다.
- `throw Error(…)`는 `std::runtime_error`다. 다른 타입은 `throw ErrorOf<std::invalid_argument>("키", …)`로 던진다. 그 타입을 잡던 곳은 그대로 잡는다.
- 글을 찾을 때 잠그지 않는다.

## 뷰어 플러그인

파일은 똑같고, 모든 저장소의 글은 뷰어가 모은다.

| 뷰어 | 글 | 탭 · 패널의 제목 |
|---|---|---|
| 웹 | `import { say, t, tr } from '../i18n.js'`. `t('my_repo.files.found', count)`(`%s`와 `%d`)는 모든 언어의 글이다. 도우미(`row`, `button`, `setLevel`, `host.toast` …)가 그대로 받고, `say(node, t('…'))`는 요소에, `say(node, t('…'), 'title')`은 풍선 도움말에 적는다. 화면은 하나만 보이고 바로 바뀐다. 이어 붙일 때: ``t((tr) => `${name}: ${tr('…')}`)``. `tr('…')`만 쓰면 지금 언어의 글 하나다: 캔버스와 `confirm()`에만 | `t('…')`. `addView`에는 언어가 바뀌어도 같은 `id`를 준다 |
| Qt | `QObject::tr("my_repo.files.found").arg(count)`, 글에는 `%1`. 거듭 다시 쓰는 글은 이렇게 한다. 한 번만 쓰는 글은 `say(new QLabel(panel), "my_repo.player.resume")`, `say(button, "…", "toolTip")`(Qt property의 이름), 나머지(표의 머리, 고르는 칸의 줄, 값이 든 글)는 `on_language(owner, [=] { … })`. 언어가 바뀌면 다시 쓴다(`srf_viz/qt/translator.hpp`) | `english("…")`: 제목은 이름(`--tab`)이기도 하다. 뷰어가 옮긴다 |
| 터미널 | 그리면서 부르는 `tr("…")`, `text("…", …)`. 한 번만 주는 것(메뉴 항목, 묶음, 지도 겹침, 도구)에는 키 `tr_later("…")`나 함수를 준다 | `tr_later("…")` |

웹 화면의 언어는 `?lang=`이 먼저이고, 없으면 브라우저의 언어다.

## 옮기지 않는 것

치거나 찾는 이름(토픽, 노드, 서비스, 파라미터, 옵션, 파일, 앱, 단위), ROS의 낱말(topic, node, frame, scan, odom, TF, costmap, QoS), 스크립트가 읽는 표의 머리와 값, 그리고 프로그램 밖으로 나가거나 남는 모든 것(로그, rosout, 녹화, 서비스의 답)이다.

## 한국어의 말투

읽는 사람에게 시키는 말은 "-하세요", 나머지는 "-다"로 끝낸다. 단추와 상태는 짧은 이름꼴로 쓴다. 화면에서는 App을 "앱"이라고 쓴다. 값은 쌍점 뒤에 두어 조사가 값에 따라 달라지지 않게 한다.

## 검사

```bash
python3 srf-engine/tools/check_translations.py my_repo
```

없는 키, 아무도 안 쓰는 키, 번역이 없는 글, 다른 자리표, 값이 많거나 모자란 부름, 키가 아닌 글, 소스에 남은 한국어(`--korean`이면 세기만 한다)를 보인다.
