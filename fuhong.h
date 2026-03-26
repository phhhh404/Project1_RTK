#pragma once
#ifndef LAMBDA_H
#define LAMBDA_H

// ============================
// 模糊度固定 (LAMBDA 算法) 头文件
// ============================

/* 主函数 */
int lambda_solve(int n, int m,const double *a,const double *Q,double *F_,double *s);

/* 矩阵运算函数 */
void MatrixMultiply_(int m1, int n1, int m2, int n2,
	const double M1[], const double M2[], double M3[]);

int MatrixInv(int n, double a[], double b[]);

#endif // LAMBDA_H
