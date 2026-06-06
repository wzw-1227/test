1. [ERROR] [1775469182.762026374]: map_server exception: yaml-cpp: error at line 3, column 34: bad conversion
A: 将mymap.yaml的origin: [-26.400000, -21.900000, 0] 最后一个由-nan->0


2.location.py  144行，传入的矩阵T是4x4的，不用进行切片
 q = tf_conversions.transformations.quaternion_from_matrix(T)