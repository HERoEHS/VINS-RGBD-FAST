// [SW1-1959] VINS 기록 폴더 규칙(output_dir.h) 단위 테스트
//   ① 환경변수가 이긴다(명시)  ② yaml output_path 가 비어 있지 않으면 그대로(명시)
//   ③ EDIE_DATA_ROOT → <그 값>/logs/vins(명시 아님, 상대 경로면 "" + 사유)
//   ④ edieOS + 마운트 → <system_root>/data/logs/vins(폴더는 안 만듦),
//      마운트 아님 → "" + "/var/lib/edie not mounted"(홈으로 안 감)
//   ⑤ Ubuntu·모르는 이름 → 홈(시스템 자리가 쓸 수 있어도), HOME 비면 "" + "HOME empty"
//   Prepare: 부모까지 만들고 쓸 수 있으면 true, 빈 경로·파일 자리면 false / 쓰기 간격(처음 즉시, 10 s 안엔 안 씀)
//   파서·ReadOsName·IsMountPoint
#include <gtest/gtest.h>

#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "../src/utility/output_dir.h"

namespace
{

// 시험마다 쓰는 임시 폴더(끝나면 지운다)
class TempDir
{
public:
  TempDir()
  {
    char tmpl[] = "/tmp/vins_output_dir_test.XXXXXX";
    const char * p = ::mkdtemp(tmpl);
    path_ = p ? p : "";
  }
  ~TempDir()
  {
    if (!path_.empty()) {
      const std::string cmd = "rm -rf '" + path_ + "'";
      (void)std::system(cmd.c_str());
    }
  }
  const std::string & path() const { return path_; }

private:
  std::string path_;
};

// 실제 진입점 Resolve() 가 EDIE_DATA_ROOT 이름을 맞게 읽고 명시로 보지 않는지(서비스가 늘 받는 값 — 명시면 궤적 CSV 가 쌓인다).
// 순수 함수 ResolveFrom 시험만으로는 환경변수 이름 오타를 못 잡는다(critic 1차).
TEST(OutputDir, ResolveReadsDataRootEnvNotExplicit)
{
  const char * old_dir = std::getenv(vins_output_dir::kDirEnv);
  const char * old_data = std::getenv(vins_output_dir::kDataEnv);
  const std::string keep_dir = old_dir ? old_dir : "";
  const std::string keep_data = old_data ? old_data : "";
  ::unsetenv(vins_output_dir::kDirEnv);
  ::setenv("EDIE_DATA_ROOT", "/tmp/vins_output_dir_resolve_data", 1);
  const auto r = vins_output_dir::Resolve("");
  EXPECT_EQ(r.dir, "/tmp/vins_output_dir_resolve_data/logs/vins");
  EXPECT_FALSE(r.explicit_dir);
  const auto r2 = vins_output_dir::Resolve("/tmp/from_yaml");  // yaml 이 EDIE_DATA_ROOT 보다 먼저
  EXPECT_EQ(r2.dir, "/tmp/from_yaml");
  EXPECT_TRUE(r2.explicit_dir);
  if (old_dir) {::setenv(vins_output_dir::kDirEnv, keep_dir.c_str(), 1);}
  if (old_data) {::setenv("EDIE_DATA_ROOT", keep_data.c_str(), 1);} else {::unsetenv("EDIE_DATA_ROOT");}
}

// 조립 시험: 가짜 os-release(edieOS)로 읽은 이름과 마운트 확인 결과가 맞는 자리에 들어가는지.
// "/" 는 마운트 지점, 임시 폴더는 아님 — 마운트 판정을 뒤집으면 여기서 잡힌다(critic 1차).
TEST(OutputDir, ResolveWithUsesOsReleaseAndMount)
{
  TempDir t;
  const std::string osr = t.path() + "/os-release";
  {
    std::ofstream f(osr);
    f << "NAME=\"edieOS\"\n";
  }
  const char * old_dir = std::getenv(vins_output_dir::kDirEnv);
  const char * old_data = std::getenv(vins_output_dir::kDataEnv);
  const std::string keep_dir = old_dir ? old_dir : "";
  const std::string keep_data = old_data ? old_data : "";
  ::unsetenv(vins_output_dir::kDirEnv);
  ::unsetenv(vins_output_dir::kDataEnv);
  const auto mounted = vins_output_dir::ResolveWith("", {osr}, "/");
  EXPECT_EQ(mounted.dir, "//data/logs/vins");
  const auto not_mounted = vins_output_dir::ResolveWith("", {osr}, t.path());
  EXPECT_TRUE(not_mounted.dir.empty());
  EXPECT_EQ(not_mounted.why, "/var/lib/edie not mounted");
  if (old_dir) {::setenv(vins_output_dir::kDirEnv, keep_dir.c_str(), 1);}
  if (old_data) {::setenv(vins_output_dir::kDataEnv, keep_data.c_str(), 1);}
}

TEST(OutputDir, EnvWins)
{
  TempDir t;
  const auto r = vins_output_dir::ResolveFrom(
    "/x/env", "/y/yaml", "/var/lib/edie/data", "edieOS", "/home/u", t.path(), true);
  EXPECT_EQ(r.dir, "/x/env");
  EXPECT_TRUE(r.explicit_dir);
}

TEST(OutputDir, YamlExplicitWinsOverRule)
{
  TempDir t;
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "/y/yaml", "/var/lib/edie/data", "edieOS", "/home/u", t.path(), true);
  EXPECT_EQ(r.dir, "/y/yaml");
  EXPECT_TRUE(r.explicit_dir);
  // 빈 환경변수는 없는 것과 같다
  const auto r2 = vins_output_dir::ResolveFrom(
    "", "/y/yaml", "/var/lib/edie/data", "Ubuntu", nullptr, t.path(), false);
  EXPECT_EQ(r2.dir, "/y/yaml");
}

TEST(OutputDir, DataRootAbsoluteWinsAndIsNotExplicit)
{
  TempDir t;
  // os·마운트가 시스템 자리를 가리켜도 EDIE_DATA_ROOT 가 먼저다. 명시가 아니라 궤적 CSV 는 안 쓴다.
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", "/var/lib/edie/data", "edieOS", "/home/edie", t.path(), true);
  EXPECT_EQ(r.dir, "/var/lib/edie/data/logs/vins");
  EXPECT_FALSE(r.explicit_dir);
  EXPECT_TRUE(r.why.empty());
}

TEST(OutputDir, DataRootRelativeGivesEmptyAndWhy)
{
  TempDir t;
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", "var/lib/edie/data", "Ubuntu", "/home/edie", t.path(), false);
  EXPECT_TRUE(r.dir.empty());
  EXPECT_FALSE(r.explicit_dir);
  EXPECT_EQ(r.why, "EDIE_DATA_ROOT not absolute");
}

TEST(OutputDir, EdieOsMountedUsesSystemRoot)
{
  TempDir t;
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "edieOS", nullptr, t.path(), true);
  EXPECT_EQ(r.dir, t.path() + "/data/logs/vins");
  EXPECT_FALSE(r.explicit_dir);
  EXPECT_TRUE(r.why.empty());
}

// 옛 RootWritableSystemRoot 와 반대: system_root 가 없어도 만들지 않는다.
TEST(OutputDir, EdieOsNotMountedDoesNotCreateSystemRoot)
{
  TempDir t;
  const std::string sys = t.path() + "/var_lib_edie";  // 아직 없음
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "edieOS", "/home/edie", sys, false);
  EXPECT_TRUE(r.dir.empty());
  EXPECT_FALSE(r.explicit_dir);
  EXPECT_EQ(r.why, "/var/lib/edie not mounted");
  struct stat st {};
  EXPECT_NE(::stat(sys.c_str(), &st), 0);  // 만들지 않았다
}

TEST(OutputDir, EdieOsNotMountedStaysEmptyEvenWithExistingSystemRootAndHome)
{
  TempDir t;
  const std::string sys = t.path() + "/var_lib_edie";
  ASSERT_EQ(::mkdir(sys.c_str(), 0755), 0);
  // 폴더가 있고 쓸 수 있어도 마운트 지점이 아니면 홈으로 물러서지 않는다.
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "edieOS", "/home/edie", sys, false);
  EXPECT_TRUE(r.dir.empty());
  EXPECT_FALSE(r.explicit_dir);
  EXPECT_EQ(r.why, "/var/lib/edie not mounted");
}

TEST(OutputDir, EdieOsMountedWinsOverHome)
{
  TempDir t;
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "edieOS", "/home/edie", t.path(), true);
  EXPECT_EQ(r.dir, t.path() + "/data/logs/vins");
  EXPECT_FALSE(r.explicit_dir);
}

TEST(OutputDir, UbuntuUsesHomeEvenIfSystemWritable)
{
  TempDir t;
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "Ubuntu", "/home/edie", t.path(), true);
  EXPECT_EQ(r.dir, "/home/edie/.edie/logs/vins");
  EXPECT_FALSE(r.explicit_dir);
}

TEST(OutputDir, UnknownOsUsesHome)
{
  TempDir t;
  const auto debian = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "Debian", "/home/u", t.path(), true);
  EXPECT_EQ(debian.dir, "/home/u/.edie/logs/vins");
  EXPECT_FALSE(debian.explicit_dir);
  const auto empty = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "", "/home/u", t.path(), true);
  EXPECT_EQ(empty.dir, "/home/u/.edie/logs/vins");
  EXPECT_FALSE(empty.explicit_dir);
}

TEST(OutputDir, HomeEmptyGivesEmptyAndWhy)
{
  TempDir t;
  const auto r = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "Ubuntu", nullptr, t.path(), true);
  EXPECT_TRUE(r.dir.empty());
  EXPECT_FALSE(r.explicit_dir);
  EXPECT_EQ(r.why, "HOME empty");
  const auto r2 = vins_output_dir::ResolveFrom(
    nullptr, "", nullptr, "Debian", "", t.path(), true);
  EXPECT_TRUE(r2.dir.empty());
  EXPECT_EQ(r2.why, "HOME empty");
}

TEST(OutputDir, OsNameFromParsesNameOnly)
{
  {
    std::istringstream in("NAME=\"edieOS\"\n");
    EXPECT_EQ(vins_output_dir::detail::OsNameFrom(in), "edieOS");
  }
  {
    std::istringstream in("NAME='Ubuntu'\n");
    EXPECT_EQ(vins_output_dir::detail::OsNameFrom(in), "Ubuntu");
  }
  {
    std::istringstream in("NAME=Debian\n");
    EXPECT_EQ(vins_output_dir::detail::OsNameFrom(in), "Debian");
  }
  {
    std::istringstream in("NAME=\"edieOS\"\r\n");
    EXPECT_EQ(vins_output_dir::detail::OsNameFrom(in), "edieOS");
  }
  {
    std::istringstream in("ID=edie\nVERSION_ID=1.0\n");
    EXPECT_EQ(vins_output_dir::detail::OsNameFrom(in), "");
  }
  {
    std::istringstream in("PRETTY_NAME=\"edieOS 1.0\"\n");
    EXPECT_EQ(vins_output_dir::detail::OsNameFrom(in), "");
  }
  {
    std::istringstream in("");
    EXPECT_EQ(vins_output_dir::detail::OsNameFrom(in), "");
  }
}

TEST(OutputDir, ReadOsNameFallsBackOnlyWhenMissing)
{
  TempDir t;
  const std::string second = t.path() + "/os-release.second";
  std::ofstream(second) << "NAME=Ubuntu\n";
  const auto r = vins_output_dir::detail::ReadOsName({t.path() + "/missing", second});
  EXPECT_EQ(r, "Ubuntu");

  // 첫 파일이 있으나 NAME 이 없으면 ""(둘째를 보지 않는다)
  const std::string first_no_name = t.path() + "/os-release.first";
  std::ofstream(first_no_name) << "PRETTY_NAME=\"Generic\"\n";
  const auto r2 = vins_output_dir::detail::ReadOsName({first_no_name, second});
  EXPECT_EQ(r2, "");

  // 둘 다 없음
  const auto r3 = vins_output_dir::detail::ReadOsName(
    {t.path() + "/no1", t.path() + "/no2"});
  EXPECT_EQ(r3, "");
}

TEST(OutputDir, IsMountPointCases)
{
  TempDir t;
  EXPECT_TRUE(vins_output_dir::detail::IsMountPoint("/"));
  struct stat st {};
  if (::lstat("/proc", &st) == 0) {
    EXPECT_TRUE(vins_output_dir::detail::IsMountPoint("/proc"));
  }
  EXPECT_FALSE(vins_output_dir::detail::IsMountPoint(t.path()));

  const std::string link = t.path() + "/link_to_self";
  ASSERT_EQ(::symlink(t.path().c_str(), link.c_str()), 0);
  EXPECT_FALSE(vins_output_dir::detail::IsMountPoint(link));
  EXPECT_FALSE(vins_output_dir::detail::IsMountPoint(t.path() + "/no/such/path"));
}

TEST(OutputDir, PrepareCreatesNestedAndRejectsBad)
{
  TempDir t;
  const std::string nested = t.path() + "/a/b/c";
  EXPECT_TRUE(vins_output_dir::Prepare(nested));
  EXPECT_TRUE(vins_output_dir::IsWritableDir(nested));
  EXPECT_TRUE(vins_output_dir::Prepare(nested));  // 이미 있어도 true
  EXPECT_FALSE(vins_output_dir::Prepare(""));
  const std::string file = t.path() + "/file";
  std::ofstream(file) << "x";
  EXPECT_FALSE(vins_output_dir::Prepare(file));            // 파일 자리
  EXPECT_FALSE(vins_output_dir::Prepare(file + "/under"));  // 파일 아래는 못 만듦
}

// critic 1차 R1: 사람이 적은 경로는 마지막 폴더만 만든다 — 부모가 없으면 실패(옛 /tmp 설정이 eMMC 에 폴더를 새로 파지 않게)
TEST(OutputDir, PrepareExplicitCreatesOnlyLeaf)
{
  TempDir t;
  const std::string missing_parent = t.path() + "/no_parent/vins";
  EXPECT_FALSE(vins_output_dir::Prepare(missing_parent, true));
  EXPECT_FALSE(vins_output_dir::IsWritableDir(t.path() + "/no_parent"));  // 부모를 만들지 않았다
  const std::string leaf = t.path() + "/vins";
  EXPECT_TRUE(vins_output_dir::Prepare(leaf, true));   // 부모가 있으면 마지막 폴더는 만든다
  EXPECT_TRUE(vins_output_dir::Prepare(leaf, true));   // 이미 있어도 true
}

TEST(OutputDir, WriteThrottle)
{
  vins_output_dir::WriteThrottle th(10.0);
  EXPECT_TRUE(th.Due(100.0));   // 처음은 바로
  EXPECT_FALSE(th.Due(100.1));  // 프레임마다 다시 쓰지 않음
  EXPECT_FALSE(th.Due(109.9));
  EXPECT_TRUE(th.Due(110.0));   // 10 s 지나면 다시
  EXPECT_FALSE(th.Due(115.0));
}

}  // namespace
