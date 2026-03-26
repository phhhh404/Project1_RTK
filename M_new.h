#include <vector>
#include <iostream>
#include <stdexcept>  // 用于抛出异常（处理非法运算）
#include <cmath>      // 用于浮点误差判断
#include <iomanip>    // 修正：去掉多余的"<"，正确引入格式化头文件

using namespace std;

// 矩阵结构体：基于vector实现，支持动态维度与核心线性代数运算
struct M {
	int rows;                  // 矩阵行数
	int cols;                  // 矩阵列数
	vector<vector<double>> data;  // 矩阵数据（rows行cols列）

	// ------------------- 1. 构造函数：初始化rows×cols矩阵（默认值0.0） -------------------
	M(int rows, int cols) : rows(rows), cols(cols) {
		// 合法性检查：行数、列数需为正整数
		if (rows <= 0 || cols <= 0) {
			throw invalid_argument("矩阵行数、列数必须为正整数！");
		}
		// 初始化数据：rows个行向量，每个行向量含cols个0.0
		data.resize(rows, vector<double>(cols, 0.0));
	}

	// ------------------- 2. 矩阵加法：M = M1 + M2（需同维度） -------------------
	M operator+(const M& other) const {
		// 检查维度匹配：行数、列数必须完全相同
		if (rows != other.rows || cols != other.cols) {
			throw invalid_argument("矩阵加法：两矩阵维度不匹配（需同rows×cols）！");
		}
		M res(rows, cols);  // 结果矩阵
		for (int i = 0; i < rows; ++i) {
			for (int j = 0; j < cols; ++j) {
				res.data[i][j] = data[i][j] + other.data[i][j];
			}
		}
		return res;
	}
	// ------------------- 新增：矩阵减法（M = M1 - M2） -------------------
	M operator-(const M& other) const {
		// 合法性检查：两矩阵必须同维度（行数、列数完全一致）
		if (this->rows != other.rows || this->cols != other.cols) {
			throw invalid_argument(
				"矩阵减法：两矩阵维度不匹配！"
				
			);
		}
		// 初始化结果矩阵（维度与输入矩阵一致，初始值0.0）
		M res(this->rows, this->cols);
		// 逐元素计算：res[i][j] = 被减矩阵[i][j] - 减矩阵[i][j]
		for (int i = 0; i < this->rows; ++i) {
			for (int j = 0; j < this->cols; ++j) {
				res.data[i][j] = this->data[i][j] - other.data[i][j];
			}
		}
		return res;
	}
	// ------------------- 3. 矩阵乘法：M = M1 × M2（M1.cols = M2.rows） -------------------
	M operator*(const M& other) const {
		// 检查维度匹配：左矩阵列数 = 右矩阵行数
		if (cols != other.rows) {
			throw invalid_argument("矩阵乘法：左矩阵列数需等于右矩阵行数！");
		}
		M res(rows, other.cols);  // 结果矩阵：rows（左行数）× other.cols（右列数）
		for (int i = 0; i < rows; ++i) {          // 左矩阵的行
			for (int j = 0; j < other.cols; ++j) {  // 右矩阵的列
				double sum = 0.0;
				for (int k = 0; k < cols; ++k) {  // 左列=右行，循环累加
					sum += data[i][k] * other.data[k][j];
				}
				res.data[i][j] = sum;
			}
		}
		return res;
	}

	// ------------------- 4. 矩阵转置：M^T（rows×cols → cols×rows） -------------------
	M transpose() const {
		M res(cols, rows);  // 结果矩阵：原列数→行数，原行数→列数
		for (int i = 0; i < rows; ++i) {
			for (int j = 0; j < cols; ++j) {
				res.data[j][i] = data[i][j];  // 原(i,j) → 转置后(j,i)
			}
		}
		return res;
	}

	// ===================== 新版：高斯消元法求逆（Gauss–Jordan） =====================
	M inverse() const {
		if (rows != cols) {
			throw invalid_argument("inverse(): 仅支持方阵求逆！");
		}
		int n = rows;

		// 构造扩展矩阵 [A | I]
		M A(n, n);
		M I(n, n);
		A.data = data;
		for (int i = 0; i < n; i++) I.data[i][i] = 1.0;

		// 高斯-约旦消元
		for (int col = 0; col < n; col++) {

			// 1. 寻找当前列的主元（绝对值最大）
			int pivot = col;
			for (int row = col + 1; row < n; row++) {
				if (fabs(A.data[row][col]) > fabs(A.data[pivot][col])) {
					pivot = row;
				}
			}

			// 主元为0 → 奇异矩阵
			if (fabs(A.data[pivot][col]) < 1e-14) {
				throw runtime_error("inverse(): 矩阵奇异，无法求逆！");
			}

			// 2. 如有必要，把主元行换到当前行
			if (pivot != col) {
				swap(A.data[pivot], A.data[col]);
				swap(I.data[pivot], I.data[col]);
			}

			// 3. 归一化主元 A[col][col] 使其变成 1
			double diag = A.data[col][col];
			for (int j = 0; j < n; j++) {
				A.data[col][j] /= diag;
				I.data[col][j] /= diag;
			}

			// 4. 将其他行的当前列消为 0
			for (int row = 0; row < n; row++) {
				if (row == col) continue;

				double factor = A.data[row][col];
				for (int j = 0; j < n; j++) {
					A.data[row][j] -= factor * A.data[col][j];
					I.data[row][j] -= factor * I.data[col][j];
				}
			}
		}

		// 最终 A = I, I = A^{-1}
		return I;
	}

	//判断是否可逆
	bool isInvertible() const {
		// 1. 第一步：可逆矩阵必须是方阵（行数=列数）
		if (rows != cols) {
			return false;  // 非方阵直接返回不可逆
		}
		// 2. 第二步：方阵可逆的充要条件是行列式≠0（浮点误差阈值1e-10）
		double determinant = this->det();  // 调用私有det()函数计算行列式
		return fabs(determinant) > 1e-10;  // 绝对值大于阈值则可逆
	}

	// ------------------- 辅助函数：打印矩阵（便于调试） -------------------
	void print(const string& name = "Matrix") const {
		cout << "Matrix" << " (" << rows << "×" << cols << "):" << endl;
		for (const auto& row : data) {
			for (double val : row) {
				cout << fixed << setprecision(4) << val << "\t";  // 保留4位小数，对齐
			}
			cout << endl;
		}
		cout << endl;
	}

	// ------------------- 新增：删除指定行（返回删除后的新矩阵，原矩阵不变） -------------------
	M removeRow(int r) const {
		// 合法性检查：行索引必须在[0, rows-1]范围内
		if (r < 0 || r >= rows) {
			throw out_of_range("removeRow(): 行索引超出矩阵范围！");
		}
		// 新矩阵维度：行数-1，列数不变
		M res(rows - 1, cols);
		int resRow = 0;
		for (int i = 0; i < rows; ++i) {
			if (i == r) continue;  // 跳过要删除的行
			// 复制当前行到新矩阵
			for (int j = 0; j < cols; ++j) {
				res.data[resRow][j] = data[i][j];
			}
			resRow++;
		}
		return res;
	}

	// ------------------- 新增：删除指定列（返回删除后的新矩阵，原矩阵不变） -------------------
	M removeCol(int c) const {
		// 合法性检查：列索引必须在[0, cols-1]范围内
		if (c < 0 || c >= cols) {
			throw out_of_range("removeCol(): 列索引超出矩阵范围！");
		}
		// 新矩阵维度：行数不变，列数-1
		M res(rows, cols - 1);
		int resCol = 0;
		for (int j = 0; j < cols; ++j) {
			if (j == c) continue;  // 跳过要删除的列
			// 复制当前列到新矩阵
			for (int i = 0; i < rows; ++i) {
				res.data[i][resCol] = data[i][j];
			}
			resCol++;
		}
		return res;
	}
	// ------------------- 新增：提取某一行 -------------------
	M row(int r) const {
		if (r < 0 || r >= rows) {
			throw out_of_range("row(): 行索引超出范围！");
		}
		M res(1, cols);
		for (int j = 0; j < cols; ++j) {
			res.data[0][j] = data[r][j];
		}
		return res;
	}
	M submatrix(int removeRow, int removeCol) const {
		int n = rows;
		M res(n - 1, n - 1);  // 子矩阵维度：(n-1)×(n-1)
		int resRow = 0, resCol = 0;
		for (int i = 0; i < n; ++i) {
			if (i == removeRow) continue;  // 跳过要删除的行
			resCol = 0;
			for (int j = 0; j < n; ++j) {
				if (j == removeCol) continue;  // 跳过要删除的列
				res.data[resRow][resCol] = data[i][j];
				resCol++;
			}
			resRow++;
		}
		return res;
	}
	// ------------------- 新增：提取某一列 -------------------
	M col(int c) const {
		if (c < 0 || c >= cols) {
			throw out_of_range("col(): 列索引超出范围！");
		}
		M res(rows, 1);
		for (int i = 0; i < rows; ++i) {
			res.data[i][0] = data[i][c];
		}
		return res;
	}
	// ------------------- 核心：LAMBDA方法的Cholesky分解（Q = L^T * D * L） -------------------
   // 输入：Q（n阶对称正定矩阵，协因数矩阵）
   // 输出：L（n阶单位下三角矩阵）、D（n阶对角矩阵）
	void choleskyLambda(M& L, M& D) const {
		// 1. 分解前合法性检查：Q必须是方阵
		if (rows != cols) {
			throw invalid_argument("Cholesky分解仅支持方阵！");
		};
		int n = rows;  // n阶矩阵，用rows/cols均可（方阵）

		// 2. 检查Q的对称性（浮点误差阈值1e-10）
		M Q_T = this->transpose();
		bool isSymmetric = true;
		for (int i = 0; i < n; ++i) {
			for (int j = 0; j < n; ++j) {
				if (fabs(data[i][j] - Q_T.data[i][j]) > 1e-10) {
					isSymmetric = false;
					break;
				}
			}
			if (!isSymmetric) break;
		}
		if (!isSymmetric) {
			throw invalid_argument("Cholesky分解：输入矩阵Q非对称，无法分解！");
		}

		// 3. 初始化L（单位下三角矩阵）和D（对角矩阵）
		L = M(n,n); 
		for (int m = 0; m < n; m++) {
			L.data[m][m] = 1;
		
		}// 调用重载构造：n阶单位矩阵（L[i][i]=1，其余0）
		D = M(n, n);  // n×n零矩阵（后续仅赋值对角元）

		// 4. 核心循环：逐列计算D和L（支持任意n阶）
		for (int j = 0; j < n; ++j) {  // 外层：按列遍历（j从0到n-1）
			// 4.1 计算D的对角元 D[j][j] = Q[j][j] - sum(D[k][k] * L[j][k]^2)（k从0到j-1）
			double sumDL2 = 0.0;
			for (int k = 0; k < j; ++k) {
				sumDL2 += D.data[k][k] * L.data[j][k] * L.data[j][k];
			}
			D.data[j][j] = data[j][j] - sumDL2;

			// 检查D[j][j]是否>0（确保Q正定，否则无法分解）
			if (D.data[j][j] <= 1e-10) {
				throw runtime_error("Cholesky分解：矩阵Q非正定");
			}

			// 4.2 计算L的下三角非对角元 L[i][j] = (Q[i][j] - sum(D[k][k] * L[i][k] * L[j][k])) / D[j][j]（i从j+1到n-1）
			for (int i = j + 1; i < n; ++i) {
				double sumDLL = 0.0;
				for (int k = 0; k < j; ++k) {
					sumDLL += D.data[k][k] * L.data[i][k] * L.data[j][k];
				}
				L.data[i][j] = (data[i][j] - sumDLL) / D.data[j][j];
			}
		}
	}


private:
	// 优化：高斯消元法计算行列式
	double det() const {
		int n = rows;
		if (n != cols) {
			throw invalid_argument("行列式计算仅支持方阵！");
		}
		if (n == 0) return 1.0;  // 空矩阵特殊处理

		// 复制矩阵数据（避免修改原矩阵）
		vector<vector<double>> mat = data;
		double det_val = 1.0;    // 行列式结果
		int sign = 1;            // 行交换次数的符号（偶数次为1，奇数次为-1）

		for (int col = 0; col < n; ++col) {  // 按列处理（主元列）
			// 1. 寻找当前列中下方（包括当前行）绝对值最大的元素作为主元（避免除以0，提升稳定性）
			int pivot_row = col;
			for (int row = col; row < n; ++row) {
				if (fabs(mat[row][col]) > fabs(mat[pivot_row][col])) {
					pivot_row = row;
				}
			}

			// 2. 如果主元为0（矩阵奇异，行列式为0）
			if (fabs(mat[pivot_row][col]) < 1e-10) {
				return 0.0;
			}

			// 3. 交换当前行与主元行（若需要），并记录符号变化
			if (pivot_row != col) {
				swap(mat[col], mat[pivot_row]);
				sign *= -1;  // 每交换一次行，行列式符号翻转
			}

			// 4. 累积主元（上三角矩阵对角线元素）
			det_val *= mat[col][col];

			// 5. 消去当前列下方的元素（化为上三角矩阵，此处仅需保证下三角为0，无需严格归一化）
			for (int row = col + 1; row < n; ++row) {
				double factor = mat[row][col] / mat[col][col];  // 消元系数
				for (int c = col; c < n; ++c) {                 // 从当前列开始消元
					mat[row][c] -= factor * mat[col][c];
				}
			}
		}

		// 最终行列式 = 对角线乘积 × 行交换符号
		return det_val * sign;
	}

	// ------------------- 私有辅助函数2：获取子矩阵（去掉第i行第j列后的矩阵） -------------------
	

	// ------------------- 私有辅助函数3：计算代数余子式矩阵 -------------------
	M cofactor() const {
		int n = rows;
		M res(n, n);
		for (int i = 0; i < n; ++i) {
			for (int j = 0; j < n; ++j) {
				// 代数余子式 = (-1)^(i+j) × 余子式（子矩阵行列式）
				double sign = ((i + j) % 2 == 0) ? 1.0 : -1.0;
				res.data[i][j] = sign * this->submatrix(i, j).det();  // 加this->，增强兼容性
			}
		}
		return res;
	}
};

