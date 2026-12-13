# 缓存容量及内存检查

在独立工作树的 build 目录下用以下补充用例调用原 M3 检查。填满 24,576 个展开位姿后，新的越界输入仍被拒绝，原有记录仍可命中。两个检测器均无报错，编译及运行退出码为 0。

~~~text
PASS: 24611 ASan + UBSan lattice, probe and capacity checks
~~~

从独立工作树的 src/tare_planner 目录执行。TMP 指向工作树内本轮临时构建目录。

~~~bash
g++ -std=c++17 -O0 -g0 -fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie -no-pie -Iinclude -Itests "$TMP/cache_capacity.cpp" -o "$TMP/cache_capacity"
UBSAN_OPTIONS=halt_on_error=1 "$TMP/cache_capacity"
~~~

~~~cpp
#define main full_m3_suite
#include "xytheta_m3_graph_test.cpp"
#undef main
int main() {
  testLatticeStorageAndExactYaw();
  testProbeReuse();
  Map map = makeBaseMap(40, 40);
  HtGateParams gate;
  gate.footprint_radius = .3;
  prepareMapFootprints(map, {}, gate.footprint_radius, gate.min_probability, true);
  sparse_detail::ProbeCache cache;
  for (int i = 0; i < 24576; ++i) {
    const Pose2 p{i * 1e-6, 0, 0};
    const lattice_detail::SampleAddress sample{p, 0};
    check(cache.permits(&map, gate, p, p, &sample, true));
  }
  const Pose2 outside{2.1, 0, 0};
  const lattice_detail::SampleAddress over{outside, 0}, first{{}, 0};
  check(!cache.permits(&map, gate, outside, outside, &over, true));
  check(cache.hits == 0);
  check(cache.permits(&map, gate, {}, {}, &first, true));
  check(cache.hits == 1);
  std::cout << "PASS: " << g_checks << " ASan + UBSan lattice, probe and capacity checks\n";
}
~~~
