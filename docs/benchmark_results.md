# Algorithm measurements

These measurements apply to the recorded input, executable, compiler, and machine. They do not establish a general speed advantage.

Measured data: [algorithms.csv](benchmarks/algorithms.csv). Run metadata: [environment.json](benchmarks/environment.json).

## Run conditions

- **timestamp_utc**: 2026-11-28T09:49:17Z
- **platform**: Linux-7.0.0-42-generic-x86_64-with-glibc2.39
- **machine**: x86_64
- **cpu**: 11th Gen Intel(R) Core(TM) i5-1145G7 @ 2.60GHz
- **logical_cpus**: 8
- **compiler**: c++ (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0
- **commit**: 3c56f44c95f93c046bdf450fd0d10a36091b3d58
- **warmups**: {"algorithms": 1, "layout": 2}
- **repeats**: {"algorithms": 5, "layout": 7, "normals": 3}
- **cache_policy**: warm cache; no eviction; input generation and index build excluded from query timing
- **numerics**: KD queries checked against brute force; layout compares same formulas and values
- **command**: {"build": "work/build-pcl", "distributions": ["uniform", "clustered", "sparse", "skewed"], "output": "outputs/ApexCloud/docs/benchmarks", "pcd": null, "sizes": [1000, 10000, 100000, 1000000], "threads": [1, 4]}

Recorded build configuration:

```text
APEXCLOUD_BENCHMARK_PCL:BOOL=ON
CMAKE_BUILD_TYPE:STRING=Release
CMAKE_CXX_COMPILER:FILEPATH=/usr/bin/c++
CMAKE_CXX_FLAGS:STRING=
CMAKE_CXX_FLAGS_RELEASE:STRING=-O3 -DNDEBUG
```

## Measurements

Each CSV row retains its own median and observed minimum/maximum. Repeated invocations remain separate rows; the report does not calculate a median from medians. The range is descriptive, not a confidence interval. Timing and throughput are taken from the measured CSV; no missing result is estimated.

`Items` is the workload count used for throughput. For `knn10_queries` it counts queries, while `Source points` counts indexed points. Missing source counts are shown as `unknown` for query rows. Serial algorithms retain their actual thread count even when the runner was invoked with another query thread count.

| Algorithm | Distribution | Source points | Items | Threads | Median ms | Min–max ms | Items/s |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| centroid | uniform | 1,000 | 1,000 | 1 | 0.007145 | 0.006977–0.009002 | 1.39958e+08 |
| covariance | uniform | 1,000 | 1,000 | 1 | 0.023424 | 0.023392–0.023802 | 4.26913e+07 |
| pass_through | uniform | 1,000 | 1,000 | 1 | 0.002628 | 0.001759–0.013685 | 3.80518e+08 |
| voxel_downsample | uniform | 1,000 | 1,000 | 1 | 0.076193 | 0.074316–0.099069 | 1.31246e+07 |
| kdtree_build | uniform | 1,000 | 1,000 | 1 | 0.137595 | 0.136055–0.149221 | 7.26771e+06 |
| knn10_queries | uniform | 1,000 | 1,000 | 1 | 4.08094 | 3.41681–4.47588 | 245042 |
| normals20 | uniform | 1,000 | 1,000 | 1 | 8.05509 | 7.31605–8.50836 | 124145 |
| pcl_pass_through | uniform | 1,000 | 1,000 | 1 | 0.004146 | 0.003855–0.006096 | 2.41196e+08 |
| pcl_voxel_downsample | uniform | 1,000 | 1,000 | 1 | 0.028189 | 0.02791–0.035398 | 3.54748e+07 |
| centroid | uniform | 1,000 | 1,000 | 1 | 0.009629 | 0.008249–0.011941 | 1.03853e+08 |
| covariance | uniform | 1,000 | 1,000 | 1 | 0.026787 | 0.025677–0.029265 | 3.73315e+07 |
| pass_through | uniform | 1,000 | 1,000 | 1 | 0.002954 | 0.002229–0.005234 | 3.38524e+08 |
| voxel_downsample | uniform | 1,000 | 1,000 | 1 | 0.10398 | 0.085–0.24894 | 9.61723e+06 |
| kdtree_build | uniform | 1,000 | 1,000 | 1 | 0.204219 | 0.183312–0.206834 | 4.8967e+06 |
| knn10_queries | uniform | 1,000 | 1,000 | 4 | 2.92908 | 1.69893–4.66145 | 341404 |
| normals20 | uniform | 1,000 | 1,000 | 4 | 5.35155 | 3.71295–7.52944 | 186862 |
| pcl_pass_through | uniform | 1,000 | 1,000 | 1 | 0.006217 | 0.005947–0.008108 | 1.60849e+08 |
| pcl_voxel_downsample | uniform | 1,000 | 1,000 | 1 | 0.032838 | 0.032389–0.049258 | 3.04525e+07 |
| centroid | clustered | 1,000 | 1,000 | 1 | 0.013135 | 0.012101–0.015119 | 7.61325e+07 |
| covariance | clustered | 1,000 | 1,000 | 1 | 0.043043 | 0.039493–0.060831 | 2.32326e+07 |
| pass_through | clustered | 1,000 | 1,000 | 1 | 0.003994 | 0.003822–0.004412 | 2.50376e+08 |
| voxel_downsample | clustered | 1,000 | 1,000 | 1 | 0.154077 | 0.150771–0.161005 | 6.49026e+06 |
| kdtree_build | clustered | 1,000 | 1,000 | 1 | 0.203365 | 0.185498–0.216629 | 4.91727e+06 |
| knn10_queries | clustered | 1,000 | 1,000 | 1 | 3.93077 | 3.90673–4.23193 | 254403 |
| normals20 | clustered | 1,000 | 1,000 | 1 | 6.61724 | 6.61233–6.78092 | 151120 |
| pcl_pass_through | clustered | 1,000 | 1,000 | 1 | 0.004126 | 0.004071–0.004315 | 2.42365e+08 |
| pcl_voxel_downsample | clustered | 1,000 | 1,000 | 1 | 0.031434 | 0.026781–0.034897 | 3.18127e+07 |
| centroid | clustered | 1,000 | 1,000 | 1 | 0.008039 | 0.007996–0.008268 | 1.24394e+08 |
| covariance | clustered | 1,000 | 1,000 | 1 | 0.027159 | 0.02709–0.027367 | 3.68202e+07 |
| pass_through | clustered | 1,000 | 1,000 | 1 | 0.002989 | 0.002758–0.004189 | 3.3456e+08 |
| voxel_downsample | clustered | 1,000 | 1,000 | 1 | 0.092313 | 0.088217–0.116624 | 1.08327e+07 |
| kdtree_build | clustered | 1,000 | 1,000 | 1 | 0.143957 | 0.135874–0.174807 | 6.94652e+06 |
| knn10_queries | clustered | 1,000 | 1,000 | 4 | 1.34116 | 1.30908–1.45344 | 745624 |
| normals20 | clustered | 1,000 | 1,000 | 4 | 2.55922 | 2.5277–2.71984 | 390744 |
| pcl_pass_through | clustered | 1,000 | 1,000 | 1 | 0.003841 | 0.003835–0.003998 | 2.60349e+08 |
| pcl_voxel_downsample | clustered | 1,000 | 1,000 | 1 | 0.025115 | 0.024389–0.031525 | 3.98168e+07 |
| centroid | sparse | 1,000 | 1,000 | 1 | 0.007892 | 0.007648–0.009231 | 1.26711e+08 |
| covariance | sparse | 1,000 | 1,000 | 1 | 0.025488 | 0.025433–0.025955 | 3.92341e+07 |
| pass_through | sparse | 1,000 | 1,000 | 1 | 0.002405 | 0.00167–0.004408 | 4.158e+08 |
| voxel_downsample | sparse | 1,000 | 1,000 | 1 | 0.072586 | 0.068597–0.08157 | 1.37768e+07 |
| kdtree_build | sparse | 1,000 | 1,000 | 1 | 0.153618 | 0.147278–0.15898 | 6.50965e+06 |
| knn10_queries | sparse | 1,000 | 1,000 | 1 | 5.10502 | 3.95344–6.12376 | 195886 |
| normals20 | sparse | 1,000 | 1,000 | 1 | 6.96198 | 6.6195–7.4688 | 143637 |
| pcl_pass_through | sparse | 1,000 | 1,000 | 1 | 0.003432 | 0.002978–0.005136 | 2.91375e+08 |
| centroid | sparse | 1,000 | 1,000 | 1 | 0.007218 | 0.007015–0.008587 | 1.38543e+08 |
| covariance | sparse | 1,000 | 1,000 | 1 | 0.02343 | 0.023365–0.023703 | 4.26803e+07 |
| pass_through | sparse | 1,000 | 1,000 | 1 | 0.001874 | 0.001597–0.003541 | 5.33618e+08 |
| voxel_downsample | sparse | 1,000 | 1,000 | 1 | 0.073249 | 0.071445–0.076225 | 1.36521e+07 |
| kdtree_build | sparse | 1,000 | 1,000 | 1 | 0.141008 | 0.1329–0.153799 | 7.0918e+06 |
| knn10_queries | sparse | 1,000 | 1,000 | 4 | 1.73388 | 1.50781–1.95118 | 576743 |
| normals20 | sparse | 1,000 | 1,000 | 4 | 3.02388 | 2.76858–3.03164 | 330701 |
| pcl_pass_through | sparse | 1,000 | 1,000 | 1 | 0.005449 | 0.003624–0.006753 | 1.8352e+08 |
| centroid | skewed | 1,000 | 1,000 | 1 | 0.008415 | 0.008296–0.011354 | 1.18835e+08 |
| covariance | skewed | 1,000 | 1,000 | 1 | 0.028614 | 0.028349–0.030154 | 3.49479e+07 |
| pass_through | skewed | 1,000 | 1,000 | 1 | 0.00722 | 0.007156–0.007822 | 1.38504e+08 |
| voxel_downsample | skewed | 1,000 | 1,000 | 1 | 0.077426 | 0.07409–0.085414 | 1.29156e+07 |
| kdtree_build | skewed | 1,000 | 1,000 | 1 | 0.132653 | 0.126311–0.143226 | 7.53847e+06 |
| knn10_queries | skewed | 1,000 | 1,000 | 1 | 2.15066 | 2.01502–2.72713 | 464973 |
| normals20 | skewed | 1,000 | 1,000 | 1 | 5.07131 | 4.96553–5.1627 | 197188 |
| pcl_pass_through | skewed | 1,000 | 1,000 | 1 | 0.005594 | 0.005559–0.005749 | 1.78763e+08 |
| pcl_voxel_downsample | skewed | 1,000 | 1,000 | 1 | 0.03052 | 0.029335–0.036153 | 3.27654e+07 |
| centroid | skewed | 1,000 | 1,000 | 1 | 0.008215 | 0.008127–0.011034 | 1.21729e+08 |
| covariance | skewed | 1,000 | 1,000 | 1 | 0.027538 | 0.027393–0.029701 | 3.63135e+07 |
| pass_through | skewed | 1,000 | 1,000 | 1 | 0.008213 | 0.008131–0.008818 | 1.21758e+08 |
| voxel_downsample | skewed | 1,000 | 1,000 | 1 | 0.094699 | 0.088365–0.114533 | 1.05598e+07 |
| kdtree_build | skewed | 1,000 | 1,000 | 1 | 0.162253 | 0.158211–0.178186 | 6.16321e+06 |
| knn10_queries | skewed | 1,000 | 1,000 | 4 | 1.26255 | 1.112–1.34966 | 792047 |
| normals20 | skewed | 1,000 | 1,000 | 4 | 2.03048 | 2.01974–2.0848 | 492495 |
| pcl_pass_through | skewed | 1,000 | 1,000 | 1 | 0.00533 | 0.005286–0.005387 | 1.87617e+08 |
| pcl_voxel_downsample | skewed | 1,000 | 1,000 | 1 | 0.028205 | 0.027041–0.034666 | 3.54547e+07 |
| centroid | uniform | 10,000 | 10,000 | 1 | 0.079876 | 0.078852–0.096814 | 1.25194e+08 |
| covariance | uniform | 10,000 | 10,000 | 1 | 0.263575 | 0.262561–0.270222 | 3.79399e+07 |
| pass_through | uniform | 10,000 | 10,000 | 1 | 0.067631 | 0.057514–0.0818 | 1.47861e+08 |
| voxel_downsample | uniform | 10,000 | 10,000 | 1 | 1.18057 | 1.1732–1.2877 | 8.47052e+06 |
| kdtree_build | uniform | 10,000 | 10,000 | 1 | 2.29929 | 2.27036–2.55749 | 4.34917e+06 |
| knn10_queries | uniform | 10,000 | 1,000 | 1 | 4.80213 | 4.72796–4.94986 | 208241 |
| normals20 | uniform | 10,000 | 10,000 | 1 | 89.9716 | 89.5226–90.4924 | 111146 |
| pcl_pass_through | uniform | 10,000 | 10,000 | 1 | 0.075746 | 0.075343–0.08086 | 1.3202e+08 |
| pcl_voxel_downsample | uniform | 10,000 | 10,000 | 1 | 0.337483 | 0.332344–0.345711 | 2.96311e+07 |
| centroid | uniform | 10,000 | 10,000 | 1 | 0.074697 | 0.074309–0.094888 | 1.33874e+08 |
| covariance | uniform | 10,000 | 10,000 | 1 | 0.247729 | 0.243897–0.257117 | 4.03667e+07 |
| pass_through | uniform | 10,000 | 10,000 | 1 | 0.056001 | 0.05295–0.065823 | 1.78568e+08 |
| voxel_downsample | uniform | 10,000 | 10,000 | 1 | 1.08526 | 1.08054–1.15813 | 9.21438e+06 |
| kdtree_build | uniform | 10,000 | 10,000 | 1 | 2.10739 | 2.07925–2.1757 | 4.74521e+06 |
| knn10_queries | uniform | 10,000 | 1,000 | 4 | 1.86663 | 1.79674–2.23278 | 535724 |
| normals20 | uniform | 10,000 | 10,000 | 4 | 38.4191 | 36.5282–40.281 | 260287 |
| pcl_pass_through | uniform | 10,000 | 10,000 | 1 | 0.090062 | 0.088416–0.102031 | 1.11035e+08 |
| pcl_voxel_downsample | uniform | 10,000 | 10,000 | 1 | 0.337581 | 0.332528–0.346667 | 2.96225e+07 |
| centroid | clustered | 10,000 | 10,000 | 1 | 0.070719 | 0.070622–0.078507 | 1.41405e+08 |
| covariance | clustered | 10,000 | 10,000 | 1 | 0.239155 | 0.23859–0.245988 | 4.18139e+07 |
| pass_through | clustered | 10,000 | 10,000 | 1 | 0.024136 | 0.023991–0.024653 | 4.14319e+08 |
| voxel_downsample | clustered | 10,000 | 10,000 | 1 | 0.975566 | 0.963626–1.23885 | 1.02505e+07 |
| kdtree_build | clustered | 10,000 | 10,000 | 1 | 1.90181 | 1.871–1.92646 | 5.25816e+06 |
| knn10_queries | clustered | 10,000 | 1,000 | 1 | 4.64855 | 4.40339–4.92806 | 215121 |
| normals20 | clustered | 10,000 | 10,000 | 1 | 84.1931 | 84.003–86.8796 | 118775 |
| pcl_pass_through | clustered | 10,000 | 10,000 | 1 | 0.033127 | 0.033007–0.038597 | 3.01869e+08 |
| pcl_voxel_downsample | clustered | 10,000 | 10,000 | 1 | 0.287806 | 0.285832–0.295529 | 3.47456e+07 |
| centroid | clustered | 10,000 | 10,000 | 1 | 0.075377 | 0.070687–0.086424 | 1.32666e+08 |
| covariance | clustered | 10,000 | 10,000 | 1 | 0.21996 | 0.217298–0.231625 | 4.54628e+07 |
| pass_through | clustered | 10,000 | 10,000 | 1 | 0.024084 | 0.024056–0.026669 | 4.15213e+08 |
| voxel_downsample | clustered | 10,000 | 10,000 | 1 | 0.902759 | 0.860212–1.02627 | 1.10772e+07 |
| kdtree_build | clustered | 10,000 | 10,000 | 1 | 2.10201 | 1.78212–2.45051 | 4.75734e+06 |
| knn10_queries | clustered | 10,000 | 1,000 | 4 | 2.04966 | 1.97249–2.4947 | 487886 |
| normals20 | clustered | 10,000 | 10,000 | 4 | 36.4637 | 35.5789–38.8738 | 274246 |
| pcl_pass_through | clustered | 10,000 | 10,000 | 1 | 0.053341 | 0.052568–0.060157 | 1.87473e+08 |
| pcl_voxel_downsample | clustered | 10,000 | 10,000 | 1 | 0.449662 | 0.436304–0.457389 | 2.22389e+07 |
| centroid | sparse | 10,000 | 10,000 | 1 | 0.079325 | 0.078603–0.085197 | 1.26064e+08 |
| covariance | sparse | 10,000 | 10,000 | 1 | 0.263105 | 0.262191–0.276944 | 3.80076e+07 |
| pass_through | sparse | 10,000 | 10,000 | 1 | 0.055009 | 0.049853–0.066267 | 1.81788e+08 |
| voxel_downsample | sparse | 10,000 | 10,000 | 1 | 1.06348 | 1.05372–1.15691 | 9.40307e+06 |
| kdtree_build | sparse | 10,000 | 10,000 | 1 | 2.28148 | 2.27613–2.35654 | 4.38312e+06 |
| knn10_queries | sparse | 10,000 | 1,000 | 1 | 4.28256 | 4.2647–4.59544 | 233505 |
| normals20 | sparse | 10,000 | 10,000 | 1 | 84.932 | 81.8822–88.4354 | 117741 |
| pcl_pass_through | sparse | 10,000 | 10,000 | 1 | 0.079195 | 0.075877–0.081601 | 1.26271e+08 |
| centroid | sparse | 10,000 | 10,000 | 1 | 0.075732 | 0.074215–0.080451 | 1.32045e+08 |
| covariance | sparse | 10,000 | 10,000 | 1 | 0.224073 | 0.214688–0.244085 | 4.46283e+07 |
| pass_through | sparse | 10,000 | 10,000 | 1 | 0.052372 | 0.046696–0.06469 | 1.90942e+08 |
| voxel_downsample | sparse | 10,000 | 10,000 | 1 | 0.992157 | 0.966515–1.17138 | 1.0079e+07 |
| kdtree_build | sparse | 10,000 | 10,000 | 1 | 2.00057 | 1.97589–2.06618 | 4.99858e+06 |
| knn10_queries | sparse | 10,000 | 1,000 | 4 | 2.02896 | 1.25922–2.10554 | 492863 |
| normals20 | sparse | 10,000 | 10,000 | 4 | 27.2303 | 24.1599–28.3521 | 367238 |
| pcl_pass_through | sparse | 10,000 | 10,000 | 1 | 0.087841 | 0.08302–0.090032 | 1.13842e+08 |
| centroid | skewed | 10,000 | 10,000 | 1 | 0.082308 | 0.081362–0.087833 | 1.21495e+08 |
| covariance | skewed | 10,000 | 10,000 | 1 | 0.271473 | 0.270668–0.273103 | 3.68361e+07 |
| pass_through | skewed | 10,000 | 10,000 | 1 | 0.08752 | 0.084584–0.123942 | 1.1426e+08 |
| voxel_downsample | skewed | 10,000 | 10,000 | 1 | 1.19768 | 1.17722–1.39613 | 8.34948e+06 |
| kdtree_build | skewed | 10,000 | 10,000 | 1 | 2.14856 | 2.13213–2.26713 | 4.65429e+06 |
| knn10_queries | skewed | 10,000 | 1,000 | 1 | 2.65338 | 2.63031–2.74806 | 376879 |
| normals20 | skewed | 10,000 | 10,000 | 1 | 57.7131 | 57.3086–58.3948 | 173271 |
| pcl_pass_through | skewed | 10,000 | 10,000 | 1 | 0.051136 | 0.050265–0.0512 | 1.95557e+08 |
| pcl_voxel_downsample | skewed | 10,000 | 10,000 | 1 | 0.357817 | 0.354337–0.370331 | 2.79472e+07 |
| centroid | skewed | 10,000 | 10,000 | 1 | 0.077583 | 0.076489–0.08188 | 1.28894e+08 |
| covariance | skewed | 10,000 | 10,000 | 1 | 0.258247 | 0.247055–0.46993 | 3.87226e+07 |
| pass_through | skewed | 10,000 | 10,000 | 1 | 0.082023 | 0.081149–0.118961 | 1.21917e+08 |
| voxel_downsample | skewed | 10,000 | 10,000 | 1 | 1.03299 | 1.01303–1.11109 | 9.68067e+06 |
| kdtree_build | skewed | 10,000 | 10,000 | 1 | 1.91159 | 1.86996–2.41564 | 5.23124e+06 |
| knn10_queries | skewed | 10,000 | 1,000 | 4 | 0.771044 | 0.71841–1.05286 | 1.29694e+06 |
| normals20 | skewed | 10,000 | 10,000 | 4 | 17.5569 | 16.7948–22.072 | 569578 |
| pcl_pass_through | skewed | 10,000 | 10,000 | 1 | 0.052537 | 0.052303–0.058819 | 1.90342e+08 |
| pcl_voxel_downsample | skewed | 10,000 | 10,000 | 1 | 0.371046 | 0.365205–0.37759 | 2.69508e+07 |
| centroid | uniform | 100,000 | 100,000 | 1 | 0.704239 | 0.674209–0.739894 | 1.41997e+08 |
| covariance | uniform | 100,000 | 100,000 | 1 | 2.12259 | 2.00193–2.21551 | 4.71123e+07 |
| pass_through | uniform | 100,000 | 100,000 | 1 | 0.565652 | 0.542932–0.601539 | 1.76787e+08 |
| voxel_downsample | uniform | 100,000 | 100,000 | 1 | 13.3961 | 11.553–14.9323 | 7.46487e+06 |
| kdtree_build | uniform | 100,000 | 100,000 | 1 | 26.0336 | 25.1155–26.2404 | 3.8412e+06 |
| knn10_queries | uniform | 100,000 | 1,000 | 1 | 5.23433 | 4.64348–6.37762 | 191046 |
| normals20 | uniform | 100,000 | 100,000 | 1 | 1336.42 | 1132.8–1442.26 | 74827 |
| pcl_pass_through | uniform | 100,000 | 100,000 | 1 | 0.884238 | 0.7979–1.22968 | 1.13092e+08 |
| pcl_voxel_downsample | uniform | 100,000 | 100,000 | 1 | 4.20118 | 4.0297–4.83851 | 2.38028e+07 |
| centroid | uniform | 100,000 | 100,000 | 1 | 0.658802 | 0.640252–0.840572 | 1.51791e+08 |
| covariance | uniform | 100,000 | 100,000 | 1 | 2.17935 | 2.10498–2.71656 | 4.58853e+07 |
| pass_through | uniform | 100,000 | 100,000 | 1 | 0.656158 | 0.615923–0.664596 | 1.52402e+08 |
| voxel_downsample | uniform | 100,000 | 100,000 | 1 | 14.6614 | 12.9932–15.1867 | 6.82062e+06 |
| kdtree_build | uniform | 100,000 | 100,000 | 1 | 29.32 | 27.3558–30.7855 | 3.41064e+06 |
| knn10_queries | uniform | 100,000 | 1,000 | 4 | 1.5246 | 1.4987–1.56209 | 655910 |
| normals20 | uniform | 100,000 | 100,000 | 4 | 457.177 | 420.598–566.721 | 218734 |
| pcl_pass_through | uniform | 100,000 | 100,000 | 1 | 1.21061 | 1.19344–1.25849 | 8.2603e+07 |
| pcl_voxel_downsample | uniform | 100,000 | 100,000 | 1 | 7.51536 | 6.8094–11.3437 | 1.33061e+07 |
| centroid | clustered | 100,000 | 100,000 | 1 | 0.961906 | 0.955129–1.00643 | 1.0396e+08 |
| covariance | clustered | 100,000 | 100,000 | 1 | 3.32495 | 3.23564–3.50551 | 3.00757e+07 |
| pass_through | clustered | 100,000 | 100,000 | 1 | 0.44383 | 0.436849–0.46173 | 2.25311e+08 |
| voxel_downsample | clustered | 100,000 | 100,000 | 1 | 18.6579 | 17.5993–22.0648 | 5.35967e+06 |
| kdtree_build | clustered | 100,000 | 100,000 | 1 | 39.7348 | 38.8052–43.449 | 2.51668e+06 |
| knn10_queries | clustered | 100,000 | 1,000 | 1 | 9.06481 | 8.35158–11.4637 | 110317 |
| normals20 | clustered | 100,000 | 100,000 | 1 | 1274.83 | 1145.89–1284.38 | 78441.8 |
| pcl_pass_through | clustered | 100,000 | 100,000 | 1 | 0.336397 | 0.325866–0.344607 | 2.97268e+08 |
| pcl_voxel_downsample | clustered | 100,000 | 100,000 | 1 | 2.38603 | 2.37304–2.68894 | 4.19106e+07 |
| centroid | clustered | 100,000 | 100,000 | 1 | 0.647846 | 0.636467–0.784366 | 1.54358e+08 |
| covariance | clustered | 100,000 | 100,000 | 1 | 2.39822 | 2.15792–2.9337 | 4.16976e+07 |
| pass_through | clustered | 100,000 | 100,000 | 1 | 0.319593 | 0.308952–0.440721 | 3.12898e+08 |
| voxel_downsample | clustered | 100,000 | 100,000 | 1 | 13.142 | 11.9013–14.8519 | 7.60922e+06 |
| kdtree_build | clustered | 100,000 | 100,000 | 1 | 29.0809 | 27.9958–29.6194 | 3.43869e+06 |
| knn10_queries | clustered | 100,000 | 1,000 | 4 | 3.15219 | 2.90376–3.4786 | 317239 |
| normals20 | clustered | 100,000 | 100,000 | 4 | 466.789 | 461.649–505.31 | 214230 |
| pcl_pass_through | clustered | 100,000 | 100,000 | 1 | 0.525083 | 0.521871–0.528896 | 1.90446e+08 |
| pcl_voxel_downsample | clustered | 100,000 | 100,000 | 1 | 3.90237 | 3.59872–4.06966 | 2.56255e+07 |
| centroid | sparse | 100,000 | 100,000 | 1 | 1.25126 | 1.16587–1.57053 | 7.99196e+07 |
| covariance | sparse | 100,000 | 100,000 | 1 | 3.94727 | 3.01008–5.80516 | 2.5334e+07 |
| pass_through | sparse | 100,000 | 100,000 | 1 | 0.786412 | 0.783974–0.796074 | 1.2716e+08 |
| voxel_downsample | sparse | 100,000 | 100,000 | 1 | 15.2615 | 14.5479–16.5848 | 6.55244e+06 |
| kdtree_build | sparse | 100,000 | 100,000 | 1 | 30.8105 | 30.0479–33.2256 | 3.24565e+06 |
| knn10_queries | sparse | 100,000 | 1,000 | 1 | 5.91228 | 5.51997–7.01383 | 169139 |
| normals20 | sparse | 100,000 | 100,000 | 1 | 1256.12 | 1228.63–1299.47 | 79610.2 |
| pcl_pass_through | sparse | 100,000 | 100,000 | 1 | 0.857952 | 0.852292–0.86541 | 1.16557e+08 |
| centroid | sparse | 100,000 | 100,000 | 1 | 0.754106 | 0.75066–0.767041 | 1.32607e+08 |
| covariance | sparse | 100,000 | 100,000 | 1 | 2.47757 | 2.41703–2.6028 | 4.03622e+07 |
| pass_through | sparse | 100,000 | 100,000 | 1 | 0.633788 | 0.633056–0.705337 | 1.57781e+08 |
| voxel_downsample | sparse | 100,000 | 100,000 | 1 | 12.7536 | 12.4797–14.2603 | 7.84094e+06 |
| kdtree_build | sparse | 100,000 | 100,000 | 1 | 29.4121 | 29.2182–29.7349 | 3.39997e+06 |
| knn10_queries | sparse | 100,000 | 1,000 | 4 | 1.78672 | 1.53624–2.52599 | 559684 |
| normals20 | sparse | 100,000 | 100,000 | 4 | 361.861 | 359.978–366.305 | 276349 |
| pcl_pass_through | sparse | 100,000 | 100,000 | 1 | 0.876779 | 0.867169–0.999411 | 1.14054e+08 |
| centroid | skewed | 100,000 | 100,000 | 1 | 0.802694 | 0.75558–1.15375 | 1.2458e+08 |
| covariance | skewed | 100,000 | 100,000 | 1 | 2.4144 | 2.40883–2.4312 | 4.14182e+07 |
| pass_through | skewed | 100,000 | 100,000 | 1 | 1.55264 | 1.54759–1.60126 | 6.44066e+07 |
| voxel_downsample | skewed | 100,000 | 100,000 | 1 | 14.6963 | 13.9898–15.456 | 6.80443e+06 |
| kdtree_build | skewed | 100,000 | 100,000 | 1 | 28.0757 | 27.993–28.3743 | 3.5618e+06 |
| knn10_queries | skewed | 100,000 | 1,000 | 1 | 4.19431 | 3.5127–5.44792 | 238418 |
| normals20 | skewed | 100,000 | 100,000 | 1 | 745.775 | 671.139–750.88 | 134089 |
| pcl_pass_through | skewed | 100,000 | 100,000 | 1 | 0.483716 | 0.47169–0.496146 | 2.06733e+08 |
| pcl_voxel_downsample | skewed | 100,000 | 100,000 | 1 | 4.82978 | 4.26749–5.51579 | 2.07049e+07 |
| centroid | skewed | 100,000 | 100,000 | 1 | 0.631733 | 0.607004–0.664358 | 1.58295e+08 |
| covariance | skewed | 100,000 | 100,000 | 1 | 2.13483 | 2.11911–2.18526 | 4.68421e+07 |
| pass_through | skewed | 100,000 | 100,000 | 1 | 1.3682 | 1.33997–1.6034 | 7.30888e+07 |
| voxel_downsample | skewed | 100,000 | 100,000 | 1 | 13.524 | 12.3644–14.104 | 7.39428e+06 |
| kdtree_build | skewed | 100,000 | 100,000 | 1 | 27.1517 | 25.6309–28.3883 | 3.68301e+06 |
| knn10_queries | skewed | 100,000 | 1,000 | 4 | 1.20231 | 1.13373–2.07023 | 831733 |
| normals20 | skewed | 100,000 | 100,000 | 4 | 221.33 | 215.092–223.615 | 451815 |
| pcl_pass_through | skewed | 100,000 | 100,000 | 1 | 0.567429 | 0.567045–0.574705 | 1.76234e+08 |
| pcl_voxel_downsample | skewed | 100,000 | 100,000 | 1 | 5.14146 | 4.79972–5.55047 | 1.94497e+07 |
| centroid | uniform | 1,000,000 | 1,000,000 | 1 | 6.77644 | 6.53206–7.22525 | 1.4757e+08 |
| covariance | uniform | 1,000,000 | 1,000,000 | 1 | 21.3279 | 20.7984–22.1459 | 4.6887e+07 |
| pass_through | uniform | 1,000,000 | 1,000,000 | 1 | 6.59145 | 6.12479–7.46505 | 1.51712e+08 |
| voxel_downsample | uniform | 1,000,000 | 1,000,000 | 1 | 200.825 | 190.609–221.932 | 4.97946e+06 |
| kdtree_build | uniform | 1,000,000 | 1,000,000 | 1 | 436.886 | 430.434–453.955 | 2.28893e+06 |
| knn10_queries | uniform | 1,000,000 | 1,000 | 1 | 13.9146 | 12.9531–14.9932 | 71867.1 |
| pcl_pass_through | uniform | 1,000,000 | 1,000,000 | 1 | 7.62652 | 7.56079–8.95943 | 1.31121e+08 |
| pcl_voxel_downsample | uniform | 1,000,000 | 1,000,000 | 1 | 71.6142 | 70.0289–78.329 | 1.39637e+07 |
| centroid | uniform | 1,000,000 | 1,000,000 | 1 | 7.50965 | 7.17231–7.79613 | 1.33162e+08 |
| covariance | uniform | 1,000,000 | 1,000,000 | 1 | 24.6499 | 23.9392–25.038 | 4.05681e+07 |
| pass_through | uniform | 1,000,000 | 1,000,000 | 1 | 7.3823 | 7.04461–8.01979 | 1.35459e+08 |
| voxel_downsample | uniform | 1,000,000 | 1,000,000 | 1 | 198.599 | 180.37–283.207 | 5.03526e+06 |
| kdtree_build | uniform | 1,000,000 | 1,000,000 | 1 | 476.971 | 450.261–483.667 | 2.09657e+06 |
| knn10_queries | uniform | 1,000,000 | 1,000 | 4 | 3.63623 | 3.27365–5.82101 | 275010 |
| pcl_pass_through | uniform | 1,000,000 | 1,000,000 | 1 | 8.71963 | 7.87594–9.68898 | 1.14684e+08 |
| pcl_voxel_downsample | uniform | 1,000,000 | 1,000,000 | 1 | 73.9697 | 73.0429–79.8746 | 1.3519e+07 |
| centroid | clustered | 1,000,000 | 1,000,000 | 1 | 6.92971 | 6.2497–7.30809 | 1.44306e+08 |
| covariance | clustered | 1,000,000 | 1,000,000 | 1 | 21.4486 | 20.7021–21.9801 | 4.6623e+07 |
| pass_through | clustered | 1,000,000 | 1,000,000 | 1 | 4.26706 | 3.75632–5.11375 | 2.34353e+08 |
| voxel_downsample | clustered | 1,000,000 | 1,000,000 | 1 | 146.102 | 143.086–156.463 | 6.84454e+06 |
| kdtree_build | clustered | 1,000,000 | 1,000,000 | 1 | 432.878 | 424.367–451.687 | 2.31012e+06 |
| knn10_queries | clustered | 1,000,000 | 1,000 | 1 | 14.0867 | 13.4972–14.7576 | 70988.7 |
| pcl_pass_through | clustered | 1,000,000 | 1,000,000 | 1 | 4.30226 | 3.96641–5.19585 | 2.32436e+08 |
| pcl_voxel_downsample | clustered | 1,000,000 | 1,000,000 | 1 | 32.8076 | 30.8906–35.6179 | 3.04808e+07 |
| centroid | clustered | 1,000,000 | 1,000,000 | 1 | 7.48267 | 7.22979–7.83424 | 1.33642e+08 |
| covariance | clustered | 1,000,000 | 1,000,000 | 1 | 21.8949 | 21.6537–23.3856 | 4.56727e+07 |
| pass_through | clustered | 1,000,000 | 1,000,000 | 1 | 3.70178 | 3.60378–5.35405 | 2.7014e+08 |
| voxel_downsample | clustered | 1,000,000 | 1,000,000 | 1 | 147.928 | 145.573–157.18 | 6.76002e+06 |
| kdtree_build | clustered | 1,000,000 | 1,000,000 | 1 | 470.281 | 428.044–506.626 | 2.12639e+06 |
| knn10_queries | clustered | 1,000,000 | 1,000 | 4 | 5.40079 | 3.89873–6.24361 | 185158 |
| pcl_pass_through | clustered | 1,000,000 | 1,000,000 | 1 | 4.50305 | 4.30816–6.32516 | 2.22072e+08 |
| pcl_voxel_downsample | clustered | 1,000,000 | 1,000,000 | 1 | 37.1167 | 36.1321–37.861 | 2.6942e+07 |
| centroid | sparse | 1,000,000 | 1,000,000 | 1 | 9.26581 | 7.30722–9.80657 | 1.07924e+08 |
| covariance | sparse | 1,000,000 | 1,000,000 | 1 | 25.9698 | 22.8905–27.2093 | 3.85062e+07 |
| pass_through | sparse | 1,000,000 | 1,000,000 | 1 | 6.96647 | 6.57964–7.86462 | 1.43545e+08 |
| voxel_downsample | sparse | 1,000,000 | 1,000,000 | 1 | 201.072 | 195.229–222.568 | 4.97333e+06 |
| kdtree_build | sparse | 1,000,000 | 1,000,000 | 1 | 472.051 | 448.606–536.02 | 2.11842e+06 |
| knn10_queries | sparse | 1,000,000 | 1,000 | 1 | 13.5177 | 13.1373–15.216 | 73976.9 |
| pcl_pass_through | sparse | 1,000,000 | 1,000,000 | 1 | 8.00219 | 7.144–9.09484 | 1.24966e+08 |
| centroid | sparse | 1,000,000 | 1,000,000 | 1 | 8.39002 | 7.57228–8.67498 | 1.19189e+08 |
| covariance | sparse | 1,000,000 | 1,000,000 | 1 | 25.5716 | 24.5445–26.7674 | 3.91059e+07 |
| pass_through | sparse | 1,000,000 | 1,000,000 | 1 | 6.73069 | 6.64937–7.08708 | 1.48573e+08 |
| voxel_downsample | sparse | 1,000,000 | 1,000,000 | 1 | 205.4 | 200.756–229.212 | 4.86854e+06 |
| kdtree_build | sparse | 1,000,000 | 1,000,000 | 1 | 578.695 | 520.723–638.828 | 1.72803e+06 |
| knn10_queries | sparse | 1,000,000 | 1,000 | 4 | 3.4873 | 3.27938–5.88793 | 286755 |
| pcl_pass_through | sparse | 1,000,000 | 1,000,000 | 1 | 9.0875 | 8.92106–9.44956 | 1.10041e+08 |
| centroid | skewed | 1,000,000 | 1,000,000 | 1 | 7.8812 | 7.726–9.57306 | 1.26884e+08 |
| covariance | skewed | 1,000,000 | 1,000,000 | 1 | 25.6327 | 25.233–26.2614 | 3.90126e+07 |
| pass_through | skewed | 1,000,000 | 1,000,000 | 1 | 18.1199 | 17.1404–18.8347 | 5.5188e+07 |
| voxel_downsample | skewed | 1,000,000 | 1,000,000 | 1 | 192.972 | 186.644–203.416 | 5.1821e+06 |
| kdtree_build | skewed | 1,000,000 | 1,000,000 | 1 | 518.888 | 506.974–525.765 | 1.9272e+06 |
| knn10_queries | skewed | 1,000,000 | 1,000 | 1 | 10.8957 | 9.86517–15.451 | 91779.1 |
| pcl_pass_through | skewed | 1,000,000 | 1,000,000 | 1 | 8.91658 | 8.11525–10.3965 | 1.12151e+08 |
| pcl_voxel_downsample | skewed | 1,000,000 | 1,000,000 | 1 | 66.1424 | 63.3287–79.0566 | 1.51189e+07 |
| centroid | skewed | 1,000,000 | 1,000,000 | 1 | 9.91155 | 8.36435–12.98 | 1.00892e+08 |
| covariance | skewed | 1,000,000 | 1,000,000 | 1 | 27.3625 | 26.4653–34.7736 | 3.65464e+07 |
| pass_through | skewed | 1,000,000 | 1,000,000 | 1 | 21.4257 | 19.7951–23.8271 | 4.6673e+07 |
| voxel_downsample | skewed | 1,000,000 | 1,000,000 | 1 | 209.52 | 205.707–223.03 | 4.77282e+06 |
| kdtree_build | skewed | 1,000,000 | 1,000,000 | 1 | 491.013 | 478.359–494.18 | 2.03661e+06 |
| knn10_queries | skewed | 1,000,000 | 1,000 | 4 | 2.5076 | 2.28748–3.20444 | 398788 |
| pcl_pass_through | skewed | 1,000,000 | 1,000,000 | 1 | 9.55096 | 7.18507–11.6062 | 1.04702e+08 |
| pcl_voxel_downsample | skewed | 1,000,000 | 1,000,000 | 1 | 62.1024 | 55.3–64.0889 | 1.61024e+07 |

## Paired PCL comparisons

Ratios are emitted only for rows with the same algorithm, distribution, source size, workload size, thread count, and recorded input/run identifiers, with a nonempty matching `run_id` and `equivalence_verified=true` on both rows. The measuring executable must compare the full outputs using appropriate tolerances and ordering rules. A matching checksum alone is insufficient. The ratio is PCL median divided by ApexCloud median; a value above 1 means the recorded ApexCloud interval was shorter.

| Algorithm | Distribution | Source points | Threads | ApexCloud ms | PCL ms | PCL / ApexCloud |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: |
| pass_through | uniform | 1,000 | 1 | 0.002628 | 0.004146 | 1.58 |
| voxel_downsample | uniform | 1,000 | 1 | 0.076193 | 0.028189 | 0.37 |
| pass_through | uniform | 1,000 | 1 | 0.002954 | 0.006217 | 2.1 |
| voxel_downsample | uniform | 1,000 | 1 | 0.10398 | 0.032838 | 0.316 |
| pass_through | clustered | 1,000 | 1 | 0.003994 | 0.004126 | 1.03 |
| voxel_downsample | clustered | 1,000 | 1 | 0.154077 | 0.031434 | 0.204 |
| pass_through | clustered | 1,000 | 1 | 0.002989 | 0.003841 | 1.29 |
| voxel_downsample | clustered | 1,000 | 1 | 0.092313 | 0.025115 | 0.272 |
| pass_through | sparse | 1,000 | 1 | 0.002405 | 0.003432 | 1.43 |
| pass_through | sparse | 1,000 | 1 | 0.001874 | 0.005449 | 2.91 |
| pass_through | skewed | 1,000 | 1 | 0.00722 | 0.005594 | 0.775 |
| voxel_downsample | skewed | 1,000 | 1 | 0.077426 | 0.03052 | 0.394 |
| pass_through | skewed | 1,000 | 1 | 0.008213 | 0.00533 | 0.649 |
| voxel_downsample | skewed | 1,000 | 1 | 0.094699 | 0.028205 | 0.298 |
| pass_through | uniform | 10,000 | 1 | 0.067631 | 0.075746 | 1.12 |
| voxel_downsample | uniform | 10,000 | 1 | 1.18057 | 0.337483 | 0.286 |
| pass_through | uniform | 10,000 | 1 | 0.056001 | 0.090062 | 1.61 |
| voxel_downsample | uniform | 10,000 | 1 | 1.08526 | 0.337581 | 0.311 |
| pass_through | clustered | 10,000 | 1 | 0.024136 | 0.033127 | 1.37 |
| voxel_downsample | clustered | 10,000 | 1 | 0.975566 | 0.287806 | 0.295 |
| pass_through | clustered | 10,000 | 1 | 0.024084 | 0.053341 | 2.21 |
| voxel_downsample | clustered | 10,000 | 1 | 0.902759 | 0.449662 | 0.498 |
| pass_through | sparse | 10,000 | 1 | 0.055009 | 0.079195 | 1.44 |
| pass_through | sparse | 10,000 | 1 | 0.052372 | 0.087841 | 1.68 |
| pass_through | skewed | 10,000 | 1 | 0.08752 | 0.051136 | 0.584 |
| voxel_downsample | skewed | 10,000 | 1 | 1.19768 | 0.357817 | 0.299 |
| pass_through | skewed | 10,000 | 1 | 0.082023 | 0.052537 | 0.641 |
| voxel_downsample | skewed | 10,000 | 1 | 1.03299 | 0.371046 | 0.359 |
| pass_through | uniform | 100,000 | 1 | 0.565652 | 0.884238 | 1.56 |
| voxel_downsample | uniform | 100,000 | 1 | 13.3961 | 4.20118 | 0.314 |
| pass_through | uniform | 100,000 | 1 | 0.656158 | 1.21061 | 1.84 |
| voxel_downsample | uniform | 100,000 | 1 | 14.6614 | 7.51536 | 0.513 |
| pass_through | clustered | 100,000 | 1 | 0.44383 | 0.336397 | 0.758 |
| voxel_downsample | clustered | 100,000 | 1 | 18.6579 | 2.38603 | 0.128 |
| pass_through | clustered | 100,000 | 1 | 0.319593 | 0.525083 | 1.64 |
| voxel_downsample | clustered | 100,000 | 1 | 13.142 | 3.90237 | 0.297 |
| pass_through | sparse | 100,000 | 1 | 0.786412 | 0.857952 | 1.09 |
| pass_through | sparse | 100,000 | 1 | 0.633788 | 0.876779 | 1.38 |
| pass_through | skewed | 100,000 | 1 | 1.55264 | 0.483716 | 0.312 |
| voxel_downsample | skewed | 100,000 | 1 | 14.6963 | 4.82978 | 0.329 |
| pass_through | skewed | 100,000 | 1 | 1.3682 | 0.567429 | 0.415 |
| voxel_downsample | skewed | 100,000 | 1 | 13.524 | 5.14146 | 0.38 |
| pass_through | uniform | 1,000,000 | 1 | 6.59145 | 7.62652 | 1.16 |
| voxel_downsample | uniform | 1,000,000 | 1 | 200.825 | 71.6142 | 0.357 |
| pass_through | uniform | 1,000,000 | 1 | 7.3823 | 8.71963 | 1.18 |
| voxel_downsample | uniform | 1,000,000 | 1 | 198.599 | 73.9697 | 0.372 |
| pass_through | clustered | 1,000,000 | 1 | 4.26706 | 4.30226 | 1.01 |
| voxel_downsample | clustered | 1,000,000 | 1 | 146.102 | 32.8076 | 0.225 |
| pass_through | clustered | 1,000,000 | 1 | 3.70178 | 4.50305 | 1.22 |
| voxel_downsample | clustered | 1,000,000 | 1 | 147.928 | 37.1167 | 0.251 |
| pass_through | sparse | 1,000,000 | 1 | 6.96647 | 8.00219 | 1.15 |
| pass_through | sparse | 1,000,000 | 1 | 6.73069 | 9.0875 | 1.35 |
| pass_through | skewed | 1,000,000 | 1 | 18.1199 | 8.91658 | 0.492 |
| voxel_downsample | skewed | 1,000,000 | 1 | 192.972 | 66.1424 | 0.343 |
| pass_through | skewed | 1,000,000 | 1 | 21.4257 | 9.55096 | 0.446 |
| voxel_downsample | skewed | 1,000,000 | 1 | 209.52 | 62.1024 | 0.296 |

## Numerical comparison logs

Output discrepancies remain visible; non-equivalent rows have no comparative speed ratio.

| Run | Validation result |
| :--- | :--- |
| 1000:uniform:1 | PCL voxel validation: max_coordinate_vector_error=0 mismatches=0 equivalent=1 |
| 1000:uniform:4 | PCL voxel validation: max_coordinate_vector_error=0 mismatches=0 equivalent=1 |
| 1000:clustered:1 | PCL voxel validation: max_coordinate_vector_error=9.34406e-06 mismatches=0 equivalent=1 |
| 1000:clustered:4 | PCL voxel validation: max_coordinate_vector_error=9.34406e-06 mismatches=0 equivalent=1 |
| 1000:sparse:1 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 1000:sparse:4 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 1000:skewed:1 | PCL voxel validation: max_coordinate_vector_error=0 mismatches=0 equivalent=1 |
| 1000:skewed:4 | PCL voxel validation: max_coordinate_vector_error=0 mismatches=0 equivalent=1 |
| 10000:uniform:1 | PCL voxel validation: max_coordinate_vector_error=0 mismatches=0 equivalent=1 |
| 10000:uniform:4 | PCL voxel validation: max_coordinate_vector_error=0 mismatches=0 equivalent=1 |
| 10000:clustered:1 | PCL voxel validation: max_coordinate_vector_error=2.4426e-05 mismatches=0 equivalent=1 |
| 10000:clustered:4 | PCL voxel validation: max_coordinate_vector_error=2.4426e-05 mismatches=0 equivalent=1 |
| 10000:sparse:1 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 10000:sparse:4 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 10000:skewed:1 | PCL voxel validation: max_coordinate_vector_error=4.26496e-06 mismatches=0 equivalent=1 |
| 10000:skewed:4 | PCL voxel validation: max_coordinate_vector_error=4.26496e-06 mismatches=0 equivalent=1 |
| 100000:uniform:1 | PCL voxel validation: max_coordinate_vector_error=1.90735e-06 mismatches=0 equivalent=1 |
| 100000:uniform:4 | PCL voxel validation: max_coordinate_vector_error=1.90735e-06 mismatches=0 equivalent=1 |
| 100000:clustered:1 | PCL voxel validation: max_coordinate_vector_error=6.67299e-05 mismatches=0 equivalent=1 |
| 100000:clustered:4 | PCL voxel validation: max_coordinate_vector_error=6.67299e-05 mismatches=0 equivalent=1 |
| 100000:sparse:1 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 100000:sparse:4 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 100000:skewed:1 | PCL voxel validation: max_coordinate_vector_error=5.3948e-06 mismatches=0 equivalent=1 |
| 100000:skewed:4 | PCL voxel validation: max_coordinate_vector_error=5.3948e-06 mismatches=0 equivalent=1 |
| 1000000:uniform:1 | PCL voxel validation: max_coordinate_vector_error=6.60725e-06 mismatches=0 equivalent=1 |
| 1000000:uniform:4 | PCL voxel validation: max_coordinate_vector_error=6.60725e-06 mismatches=0 equivalent=1 |
| 1000000:clustered:1 | PCL voxel validation: max_coordinate_vector_error=0.000422192 mismatches=0 equivalent=1 |
| 1000000:clustered:4 | PCL voxel validation: max_coordinate_vector_error=0.000422192 mismatches=0 equivalent=1 |
| 1000000:sparse:1 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 1000000:sparse:4 | Excluded PCL voxel: 32-bit bounding-grid overflow |
| 1000000:skewed:1 | PCL voxel validation: max_coordinate_vector_error=1.37541e-05 mismatches=0 equivalent=1 |
| 1000000:skewed:4 | PCL voxel validation: max_coordinate_vector_error=1.37541e-05 mismatches=0 equivalent=1 |

## Correctness and measurement scope

The harness consumes result checksums and rejects nonfinite or inconsistent repeated results. This checks repeatability, not complete algorithm correctness. KD query timing follows a separate brute-force oracle for sampled queries; index construction is timed separately. Unit tests supply analytical and independent references. PCL comparison eligibility depends on the executable's full-output checks, not on this renderer reconstructing the inputs.

Point generation and file loading occur outside the algorithm intervals. Unless metadata says otherwise, intervals include the public API call, its allocations, and checksum work inside the callable. Query intervals exclude the already-built index. Normal estimation uses its recorded smaller repeat count and may be omitted above the harness size cap. Actual requested thread counts do not imply all algorithms scale across threads.

Allocation count, allocated bytes, peak RSS, memory traffic, CPU utilization, build time, and strong/weak scaling efficiency are not measured CSV fields. `peak_rss_scope` and `allocations` entries in metadata describe this limitation; they are not measurements. Use dedicated allocation/RSS tools and controlled repeated runs before drawing memory or scalability conclusions. Warm-cache synthetic distributions do not replace validation on caller-supplied LiDAR data.
