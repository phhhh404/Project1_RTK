#include"CreateM.h"

// 核心函数M：创建rows行cols列的二维double数组，返回数组指针
double** M(int rows, int cols) {
	// 1. 合法性校验：行数/列数必须为正整数（避免无效数组）
	if (rows <= 0 || cols <= 0) {
		throw std::invalid_argument("数组行数和列数必须大于0！");
	}

	// 2. 第一步：分配“行指针数组”（存储每行的地址，本质是double*类型的数组）
	double** arr = new (std::nothrow) double*[rows];
	// 内存分配失败检查（nothrow确保分配失败时返回nullptr，而非直接崩溃）
	if (arr == nullptr) {
		throw std::bad_alloc();  // 抛出内存不足异常
	}

	// 3. 第二步：为每行分配“列数据”（每行存储cols个double元素）
	for (int i = 0; i < rows; ++i) {
		// 分配cols个double，并用()初始化所有元素为0.0（避免随机垃圾值）
		arr[i] = new (std::nothrow) double[cols]();
		// 若某一行分配失败，需释放已分配的内存（避免内存泄漏）
		if (arr[i] == nullptr) {
			// 释放前面已成功分配的行
			for (int j = 0; j < i; ++j) {
				delete[] arr[j];
			}
			// 释放行指针数组
			delete[] arr;
			throw std::bad_alloc();  // 抛出内存不足异常
		}
	}

	// 4. 返回创建好的二维double数组
	return arr;
}

// 辅助函数1：释放二维double数组的内存（必须调用，避免内存泄漏）
void freeDoubleMatrix(double** arr, int rows) {
	if (arr != nullptr) {  // 防止空指针访问
		// 先释放每行的列数据（因为每行是独立分配的）
		for (int i = 0; i < rows; ++i) {
			delete[] arr[i];
			arr[i] = nullptr;  // 置空，避免野指针
		}
		// 再释放行指针数组
		delete[] arr;
		arr = nullptr;
	}
}

//矩阵转置
double** transposeMatrix(double** matrix, int rows, int cols) {
	if (matrix == nullptr || rows <= 0 || cols <= 0) {
		throw std::invalid_argument("无效的矩阵或尺寸");
	}

	// 创建转置后的矩阵（行列数互换）
	double** result = M(cols, rows);

	// 填充转置矩阵：result[j][i] = matrix[i][j]
	for (int i = 0; i < rows; ++i) {
		for (int j = 0; j < cols; ++j) {
			result[j][i] = matrix[i][j];
		}
	}

	return result;
}

// 矩阵加法：两个rows×cols的矩阵相加，结果仍为rows×cols的矩阵
double** addMatrix(double** matrix1, double** matrix2, int rows, int cols) {
	if (matrix1 == nullptr || matrix2 == nullptr || rows <= 0 || cols <= 0) {
		throw std::invalid_argument("无效的矩阵或尺寸");
	}

	// 创建结果矩阵
	double** result = M(rows, cols);

	// 对应元素相加
	for (int i = 0; i < rows; ++i) {
		for (int j = 0; j < cols; ++j) {
			result[i][j] = matrix1[i][j] + matrix2[i][j];
		}
	}

	return result;
}

// 矩阵乘法：rows1×cols1的矩阵乘以cols1×rows2的矩阵，结果为rows1×rows2的矩阵
double** multiplyMatrix(double** matrix1, int rows1, int cols1,
	double** matrix2, int rows2, int cols2) {
	if (matrix1 == nullptr || matrix2 == nullptr) {
		throw std::invalid_argument("矩阵不能为空");
	}
	if (rows1 <= 0 || cols1 <= 0 || rows2 <= 0 || cols2 <= 0) {
		throw std::invalid_argument("矩阵尺寸必须为正数");
	}
	if (cols1 != rows2) {
		throw std::invalid_argument("第一个矩阵的列数必须等于第二个矩阵的行数");
	}

	// 创建结果矩阵（rows1行，cols2列）
	double** result = M(rows1, cols2);

	// 矩阵乘法运算
	for (int i = 0; i < rows1; ++i) {       // 结果矩阵的行
		for (int j = 0; j < cols2; ++j) {   // 结果矩阵的列
			double sum = 0.0;
			// 计算第i行第j列的元素值
			for (int k = 0; k < cols1; ++k) {  // 累加cols1次
				sum += matrix1[i][k] * matrix2[k][j];
			}
			result[i][j] = sum;
		}
	}

	return result;
}
