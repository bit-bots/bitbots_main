// Shared definitions of all kernels. All feature maps are stored as [rows][channels].
#extension GL_EXT_control_flow_attributes : enable
#extension GL_EXT_shader_16bit_storage : require
#extension GL_KHR_memory_scope_semantics : require
#extension GL_KHR_shader_subgroup_arithmetic : require
#extension GL_KHR_shader_subgroup_basic : require

// All devices have to be able to store half precision floats, but some are not able to calculate with them. Therefore,
// kernels only do this if it is an advantage, and there is an alternative for these devices.
#if defined(HALF_ARITHMETIC) || defined(COOPMAT2) || defined(COOPMAT_KHR) || defined(COOPMAT_NV)
#extension GL_EXT_shader_explicit_arithmetic_types_float16 : require
#define real4 f16vec4
#else
#define real4 vec4
#endif

// Cooperative matrices with 16x16 components in subgroup scope. JetPack 5 only provides the older NV extension.
#if defined(COOPMAT_KHR)
#extension GL_KHR_cooperative_matrix : require
#define COOPMAT
#define mat_a coopmat<float16_t, gl_ScopeSubgroup, 16, 16, gl_MatrixUseA>
#define mat_b coopmat<float16_t, gl_ScopeSubgroup, 16, 16, gl_MatrixUseB>
#define mat_acc coopmat<float, gl_ScopeSubgroup, 16, 16, gl_MatrixUseAccumulator>
#define mat_result coopmat<float16_t, gl_ScopeSubgroup, 16, 16, gl_MatrixUseAccumulator>
// (matrix, buffer, first element, stride): the memory holds the rows / the columns of the matrix consecutively
#define load_rows(m, buf, element, stride) coopMatLoad(m, buf, element, stride, gl_CooperativeMatrixLayoutRowMajor)
#define load_cols(m, buf, element, stride) coopMatLoad(m, buf, element, stride, gl_CooperativeMatrixLayoutColumnMajor)
#define store_rows(m, buf, element, stride) coopMatStore(m, buf, element, stride, gl_CooperativeMatrixLayoutRowMajor)
#define store_cols(m, buf, element, stride) coopMatStore(m, buf, element, stride, gl_CooperativeMatrixLayoutColumnMajor)
#define mul_add(a, b, acc) coopMatMulAdd(a, b, acc)
// The same for buffers with four-component elements
#define load_rows4(m, buf, element, stride) load_rows(m, buf, (element) / 4, (stride) / 4)
#define load_cols4(m, buf, element, stride) load_cols(m, buf, (element) / 4, (stride) / 4)
#elif defined(COOPMAT_NV)
#extension GL_NV_cooperative_matrix : require
#define COOPMAT
#define mat_a fcoopmatNV<16, gl_ScopeSubgroup, 16, 16>
#define mat_b fcoopmatNV<16, gl_ScopeSubgroup, 16, 16>
#define mat_acc fcoopmatNV<32, gl_ScopeSubgroup, 16, 16>
#define mat_result fcoopmatNV<16, gl_ScopeSubgroup, 16, 16>
#define load_rows(m, buf, element, stride) coopMatLoadNV(m, buf, element, stride, false)
#define load_cols(m, buf, element, stride) coopMatLoadNV(m, buf, element, stride, true)
#define store_rows(m, buf, element, stride) coopMatStoreNV(m, buf, element, stride, false)
#define store_cols(m, buf, element, stride) coopMatStoreNV(m, buf, element, stride, true)
#define mul_add(a, b, acc) coopMatMulAddNV(a, b, acc)
#endif

// Cooperative matrices of any size, which are distributed among the whole workgroup. The driver loads them from buffers
// without staging them in shared memory.
#ifdef COOPMAT2
#extension GL_KHR_cooperative_matrix : require
#extension GL_NV_cooperative_matrix2 : require
#extension GL_EXT_buffer_reference : require
#define matrix(type, rows, columns, use) coopmat<type, gl_ScopeWorkgroup, rows, columns, gl_MatrixUse##use>

// Layout of a matrix in a buffer with consecutive columns
tensorLayoutNV<2> matrix_layout(uint rows, uint columns, uint stride) {
    tensorLayoutNV<2> l = createTensorLayoutNV(2);
    l = setTensorLayoutDimensionNV(l, rows, columns);
    return setTensorLayoutStrideNV(l, stride, 1);
}
#define TRANSPOSE createTensorViewNV(2, false, 1, 0)
#endif

// Matrices are either stored row by row, or as panels of 16 channels: [channels / 16][rows][16]. With the latter, a block of
// 16x16 elements is stored consecutively and starts at any row, so the hardware is able to load it at once.
#ifdef PANELS
#define MATRIX_INDEX(row, channel, rows, stride) (((channel) / 16 * (rows) + (row)) * 16 + (channel) % 16)
#else
#define MATRIX_INDEX(row, channel, rows, stride) ((row) * (stride) + (channel))
#endif

uint matrix_index(uint row, uint channel, uint rows, uint stride) {
    return MATRIX_INDEX(row, channel, rows, stride);
}

// Rounds to the nearest value with the precision of a half precision float (Veltkamp's algorithm). Devices are allowed to
// truncate values when they are converted, which has a visible influence on the results.
vec4 round_half(vec4 v) {
    precise const vec4 scaled = v * 8193.0;  // 2^13 + 1, removes 13 of the 24 bits
    precise const vec4 difference = scaled - v;
    precise const vec4 rounded = scaled - difference;
    return rounded;
}

// Error function, maximum error 1.5e-7 (Abramowitz and Stegun, 7.1.26 with the coefficients of Numerical Recipes)
vec4 erf4(vec4 x) {
    const vec4 t = 1.0 / (1.0 + 0.5 * abs(x));
    const vec4 y = 1.0 - t * exp(-x * x - 1.26551223 + t * (1.00002368 + t * (0.37409196 + t * (0.09678418 +
        t * (-0.18628806 + t * (0.27886807 + t * (-1.13520398 + t * (1.48851587 + t * (-0.82215223 + t * 0.17087277)))))))));
    return sign(x) * y;
}

vec4 gelu(vec4 x) {
    return 0.5 * x * (1.0 + erf4(x * 0.70710678118654752));
}
