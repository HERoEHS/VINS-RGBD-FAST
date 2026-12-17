#pragma once
// [SW1-1959] VINS 기록 폴더(외부값 extrinsic_parameter.txt·궤적 CSV) 정하기 — 순수 STL+POSIX 헤더(시험에서 단독 사용).
//
// 왜: 예전엔 vio_edie.yaml 의 output_path 가 "/tmp/vins_edie_output" 로 박혀 있었다. edieOS(Yocto, root) 에는 그 폴더가
//     없어서 외부값 파일 쓰기가 발행 프레임마다 실패하고 OpenCV ERROR 가 초당 여러 번 찍혔다(2026-10-18 .127 실측).
//     개발 PC·Ubuntu 로봇에선 누군가 폴더를 만들어 둬서 안 보였다.
// 규칙(imu-ros2-wrapper offset_record.hpp·edie_vision state_path.hpp 와 같은 데이터 폴더 규칙, 2026-12-17 사용자 결정 C):
//   ① 환경변수 EDIE_VINS_OUTPUT_DIR 가 있으면 그대로         (명시)
//   ② yaml output_path 가 비어 있지 않으면 그대로             (명시 — 예전 설정·bag 재생 도구 호환)
//   ③ EDIE_DATA_ROOT 가 있으면 <EDIE_DATA_ROOT>/logs/vins      (절대 경로일 때만, 명시 아님)
//      서비스는 늘 EDIE_DATA_ROOT 를 받으므로 명시로 보면 궤적 CSV(시간당 약 8 MB)가 eMMC 에 쌓인다.
//   ④ os-release NAME 이 edieOS 이고 /var/lib/edie 가 마운트 지점이면 /var/lib/edie/data/logs/vins
//      (마운트 지점이 아니면 홈으로 안 가고 기록 안 함)
//   ⑤ 그 밖(Ubuntu·모르는 이름) → $HOME/.edie/logs/vins, HOME 도 없으면 기록 안 함
//   실행 계정(uid·euid)은 보지 않는다 — 2026-12-17 edieOS 서비스 계정이 root → edie 로 바뀌었다.
// C++14 패키지라 <filesystem> 대신 stat·mkdir·access 를 쓴다.

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <istream>
#include <string>
#include <vector>

namespace vins_output_dir
{

constexpr const char * kDirEnv = "EDIE_VINS_OUTPUT_DIR";
constexpr const char * kDataEnv = "EDIE_DATA_ROOT";
constexpr const char * kSystemRoot = "/var/lib/edie";
constexpr const char * kSystemSubdir = "data/logs/vins";
constexpr const char * kDataSubdir = "logs/vins";
constexpr const char * kHomeSubdir = ".edie/logs/vins";
// 외부값 파일은 추정이 돌 때마다(발행 프레임마다) 다시 쓰였다. 값은 천천히만 바뀌므로 이 간격으로만 쓴다(eMMC 마모 줄이기).
constexpr double kExtrinsicWritePeriodS = 10.0;

struct Resolved
{
  std::string dir;           // 기록 폴더(비어 있으면 기록 안 함)
  bool explicit_dir = false; // ①·② 처럼 사람이 직접 정했는가 — 궤적 CSV 는 이때만 쓴다(아래 설명)
  std::string why;           // dir 이 빈 사유("/var/lib/edie not mounted" | "HOME empty" | "EDIE_DATA_ROOT not absolute")
};

inline bool IsWritableDir(const std::string & path)
{
  struct stat st {};
  return !path.empty() && ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode) &&
         ::access(path.c_str(), W_OK) == 0;
}

// mkdir -p. 이미 있으면 그대로. 끝에 폴더가 있으면 true(쓰기 가능 여부는 IsWritableDir 로 따로 본다).
inline bool MakeDirs(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  std::string cur;
  std::size_t pos = 0;
  while (pos <= path.size()) {
    const std::size_t next = path.find('/', pos);
    const std::size_t end = (next == std::string::npos) ? path.size() : next;
    cur = path.substr(0, end);
    if (!cur.empty()) {
      if (::mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) {
        return false;
      }
    }
    if (next == std::string::npos) {
      break;
    }
    pos = next + 1;
  }
  struct stat st {};
  return ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

namespace detail
{
// os-release 한 파일의 NAME= 값. 줄 단위로 읽는다(셸 실행 금지).
// 끝 \r 를 먼저 벗기고 양 끝 같은 따옴표(" 또는 ')를 벗긴다. PRETTY_NAME= 에 속지 않게 줄이 NAME= 으로 시작할 때만.
inline std::string OsNameFrom(std::istream & in)
{
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("NAME=", 0) != 0) {
      continue;
    }
    std::string name = line.substr(5);
    while (!name.empty() && name.back() == '\r') {
      name.pop_back();
    }
    if (name.size() >= 2 && name.front() == name.back() &&
      (name.front() == '"' || name.front() == '\''))
    {
      name = name.substr(1, name.size() - 2);
    }
    return name;
  }
  return "";
}

// 경로 목록에서 첫 파일의 NAME= 값. 파일이 없을 때(ENOENT)만 다음 파일을 본다(os-release(5)).
// 있는데 못 읽으면 빈 이름(모르는 OS 로 간다).
inline std::string ReadOsName(const std::vector<std::string> & paths)
{
  for (const auto & path : paths) {
    struct stat st {};
    if (::stat(path.c_str(), &st) != 0) {
      if (errno == ENOENT) {
        continue;  // 없음 — 다음 파일
      }
      return "";  // 있는데 stat 실패 — 모르는 OS 로
    }
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
      return "";
    }
    return OsNameFrom(in);
  }
  return "";
}

// 마운트 지점 = lstat(p).st_dev != lstat(부모).st_dev, 또는 같은 inode("/"). 링크는 마운트 아님. 실패면 false.
// 부모는 realpath(p) 의 dirname 으로 구한다 — p 안으로 들어가지 않으므로 p 에 들어가기(x) 권한이 없어도 되고,
// Python os.path.ismount 와 같은 판정(정본 state_path.hpp 와 같다).
inline bool IsMountPoint(const std::string & p)
{
  struct stat self {};
  if (::lstat(p.c_str(), &self) != 0) {
    return false;
  }
  if (S_ISLNK(self.st_mode)) {
    return false;
  }
  char * resolved = ::realpath(p.c_str(), nullptr);
  if (resolved == nullptr) {
    return false;
  }
  const std::string real(resolved);
  ::free(resolved);
  std::string parent;
  if (real == "/") {
    parent = "/";
  } else {
    const std::size_t slash = real.find_last_of('/');
    parent = (slash == std::string::npos || slash == 0) ? "/" : real.substr(0, slash);
  }
  struct stat par {};
  if (::lstat(parent.c_str(), &par) != 0) {
    return false;
  }
  if (self.st_dev != par.st_dev) {
    return true;
  }
  return self.st_ino == par.st_ino;  // "/" — 부모가 자기 자신
}
}  // namespace detail

// 시험용으로 입력을 다 받는 판. system_root 는 만들지 않는다(마운트 지점이면 이미 있다).
inline Resolved ResolveFrom(
  const char * env, const std::string & yaml_path, const char * data_env,
  const std::string & os_name, const char * home, const std::string & system_root,
  bool system_mounted)
{
  Resolved r;
  if (env != nullptr && env[0] != '\0') {
    r.dir = env;
    r.explicit_dir = true;
    return r;
  }
  if (!yaml_path.empty()) {
    r.dir = yaml_path;
    r.explicit_dir = true;
    return r;
  }
  if (data_env != nullptr && data_env[0] != '\0') {
    if (data_env[0] != '/') {
      r.why = "EDIE_DATA_ROOT not absolute";
      return r;
    }
    r.dir = std::string(data_env) + "/" + kDataSubdir;
    return r;
  }
  if (os_name == "edieOS") {
    if (system_mounted) {
      r.dir = system_root + "/" + kSystemSubdir;
    } else {
      r.why = std::string(kSystemRoot) + " not mounted";
    }
    return r;
  }
  if (home != nullptr && home[0] != '\0') {
    r.dir = std::string(home) + "/" + kHomeSubdir;
  } else {
    r.why = "HOME empty";
  }
  return r;
}

// 실제 환경(환경변수·HOME)에 os-release 읽기·마운트 확인을 붙여 위 규칙을 적용한다.
// os-release 경로·system_root 를 받는 판을 따로 둔 까닭: 조립(읽은 이름·마운트 결과를 맞는 자리에 넘기는지)을
// 가짜 os-release 로 시험하려고 — 개발 PC(Ubuntu)에서는 실제 진입점이 마운트 확인까지 가지 않는다.
inline Resolved ResolveWith(
  const std::string & yaml_path, const std::vector<std::string> & os_release_paths,
  const std::string & system_root)
{
  return ResolveFrom(
    std::getenv(kDirEnv), yaml_path, std::getenv(kDataEnv), detail::ReadOsName(os_release_paths),
    std::getenv("HOME"), system_root, detail::IsMountPoint(system_root));
}

inline Resolved Resolve(const std::string & yaml_path)
{
  return ResolveWith(yaml_path, {"/etc/os-release", "/usr/lib/os-release"}, kSystemRoot);
}

// 폴더를 만들고 쓸 수 있으면 true. 못 쓰면 호출자는 경로를 비워 기록을 끈다(프레임마다 오류를 찍지 않게).
// explicit_dir(①·② 사람이 적은 경로)는 마지막 폴더 하나만 만든다 — 부모가 없으면 실패(기록 끔).
//   왜(critic 1차 R1): 옛 yaml(/tmp/vins_edie_output)이 새 실행 파일과 섞이면, 부모까지 만드는 방식은 edieOS 에서
//   없던 /tmp 를 eMMC 루트에 새로 만들고 궤적 CSV(시간당 약 8 MB)가 끝없이 쌓인다. 예전 코드는 오류만 찍고 디스크는 안 채웠다.
//   규칙 경로(③·④·⑤)는 우리가 고른 자리라 부모까지 만든다.
inline bool Prepare(const std::string & dir, bool explicit_dir = false)
{
  if (dir.empty()) {
    return false;
  }
  if (explicit_dir) {
    if (::mkdir(dir.c_str(), 0755) != 0 && errno != EEXIST) {
      return false;
    }
  } else {
    MakeDirs(dir);
  }
  return IsWritableDir(dir);
}

// "마지막으로 쓴 뒤 period 초가 지났는가" — 처음 한 번은 바로 쓴다.
class WriteThrottle
{
public:
  explicit WriteThrottle(double period_s) : period_s_(period_s) {}
  bool Due(double now_s)
  {
    if (has_last_ && now_s - last_s_ < period_s_) {
      return false;
    }
    has_last_ = true;
    last_s_ = now_s;
    return true;
  }

private:
  double period_s_;
  double last_s_ = 0.0;
  bool has_last_ = false;
};

}  // namespace vins_output_dir
