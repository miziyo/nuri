// 외부 OpenCL 비교기 전용 배정밀도 연산. 모든 행과 열 번호는 0에서 시작한다.
#pragma OPENCL EXTENSION cl_khr_fp64 : enable

__kernel void multiply(const int n, __global const int *row, __global const int *col,
                       __global const double *val, __global const double *x, __global double *y)
{
    int i = get_global_id(0);
    if (i >= n) return;
    double sum = 0.0;
    for (int k = row[i]; k < row[i + 1]; ++k)
        sum += val[k] * x[col[k]];
    y[i] = sum;
}

// 대각 전처리와 잔차 갱신을 한 번에 처리한다.
__kernel void update(const int n, const double alpha, __global double *x,
                     __global const double *direction, __global double *residual,
                     __global const double *product, __global const double *inverse,
                     __global double *preconditioned)
{
    int i = get_global_id(0);
    if (i >= n) return;
    x[i] += alpha * direction[i];
    residual[i] -= alpha * product[i];
    preconditioned[i] = inverse[i] * residual[i];
}

__kernel void steer(const int n, const double beta, __global const double *preconditioned,
                    __global double *direction)
{
    int i = get_global_id(0);
    if (i < n)
        direction[i] = preconditioned[i] + beta * direction[i];
}

// 그룹 안에서 내적을 합산한다. 마지막 부분합은 호스트에서 더한다.
__kernel void dot_parts(const int n, __global const double *x, __global const double *y,
                        __global double *parts, __local double *values)
{
    int local_id = get_local_id(0);
    double sum = 0.0;
    for (int i = get_global_id(0); i < n; i += get_global_size(0))
        sum += x[i] * y[i];
    values[local_id] = sum;
    barrier(CLK_LOCAL_MEM_FENCE);
    for (int stride = get_local_size(0) / 2; stride > 0; stride /= 2)
    {
        if (local_id < stride)
            values[local_id] += values[local_id + stride];
        barrier(CLK_LOCAL_MEM_FENCE);
    }
    if (local_id == 0) parts[get_group_id(0)] = values[0];
}
