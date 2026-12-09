using System;

namespace FreeformBlend.Core.Math;

/// <summary>
/// Lightweight dense linear algebra routines for B-Spline least-squares fitting and fairing.
/// </summary>
public static class DenseLinearSolver
{
    /// <summary>
    /// Solves A * x = b using Gaussian elimination with partial pivoting.
    /// </summary>
    public static double[] Solve(double[,] matrix, double[] rhs, double pivotTolerance = 1e-14)
    {
        int n = rhs.Length;
        if (matrix.GetLength(0) != n || matrix.GetLength(1) != n)
            throw new ArgumentException("Matrix dimensions must match rhs length.");

        if (n == 0)
            return Array.Empty<double>();

        var multiRhs = new double[n, 1];
        for (int i = 0; i < n; i++)
            multiRhs[i, 0] = rhs[i];

        var solved = SolveMultiRhs(matrix, multiRhs, pivotTolerance);
        var x = new double[n];
        for (int i = 0; i < n; i++)
            x[i] = solved[i, 0];
        return x;
    }

    /// <summary>
    /// Solves the multi-RHS system A * X = B where B has shape [n, rhsCount].
    /// </summary>
    public static double[,] SolveMultiRhs(double[,] matrix, double[,] rhs, double pivotTolerance = 1e-14)
    {
        int n = matrix.GetLength(0);
        int m = rhs.GetLength(1);
        if (matrix.GetLength(1) != n || rhs.GetLength(0) != n)
            throw new ArgumentException("Matrix and RHS dimensions do not match.");

        var result = new double[n, m];
        if (n == 0 || m == 0)
            return result;

        var a = (double[,])matrix.Clone();
        var b = (double[,])rhs.Clone();

        for (int col = 0; col < n; col++)
        {
            int pivotRow = col;
            double maxAbs = System.Math.Abs(a[col, col]);
            for (int row = col + 1; row < n; row++)
            {
                double entry = a[row, col];
                if (double.IsNaN(entry) || double.IsInfinity(entry))
                    throw new InvalidOperationException($"Invalid non-finite matrix entry at ({row}, {col}).");
                double val = System.Math.Abs(entry);
                if (val > maxAbs)
                {
                    maxAbs = val;
                    pivotRow = row;
                }
            }

            if (!(maxAbs >= pivotTolerance) || double.IsInfinity(maxAbs))
                throw new InvalidOperationException($"Singular or non-finite matrix at column {col} (pivot={maxAbs:E3}).");

            if (pivotRow != col)
            {
                for (int k = col; k < n; k++)
                    (a[col, k], a[pivotRow, k]) = (a[pivotRow, k], a[col, k]);
                for (int j = 0; j < m; j++)
                    (b[col, j], b[pivotRow, j]) = (b[pivotRow, j], b[col, j]);
            }

            double pivot = a[col, col];
            for (int row = col + 1; row < n; row++)
            {
                double factor = a[row, col] / pivot;
                if (factor == 0.0) continue;

                a[row, col] = 0.0;
                for (int k = col + 1; k < n; k++)
                    a[row, k] -= factor * a[col, k];
                for (int j = 0; j < m; j++)
                    b[row, j] -= factor * b[col, j];
            }
        }

        for (int row = n - 1; row >= 0; row--)
        {
            for (int j = 0; j < m; j++)
            {
                double sum = b[row, j];
                for (int k = row + 1; k < n; k++)
                    sum -= a[row, k] * result[k, j];
                result[row, j] = sum / a[row, row];
            }
        }

        return result;
    }

    /// <summary>
    /// Computes the lower-triangular Cholesky factor L such that A = L * L^T for a symmetric positive-definite matrix A.
    /// Returns false if A is not numerically positive-definite.
    /// </summary>
    public static bool TryFactorizeCholesky(double[,] matrix, out double[,] lower)
    {
        int n = matrix.GetLength(0);
        if (matrix.GetLength(1) != n)
            throw new ArgumentException("Matrix must be square.");

        lower = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double sum = matrix[i, j];
                for (int k = 0; k < j; k++)
                    sum -= lower[i, k] * lower[j, k];

                if (i == j)
                {
                    if (!(sum > 1e-15) || double.IsNaN(sum) || double.IsInfinity(sum))
                        return false;
                    lower[i, j] = System.Math.Sqrt(sum);
                }
                else
                {
                    lower[i, j] = sum / lower[j, j];
                }
            }
        }

        return true;
    }

    /// <summary>
    /// Solves (L * L^T) * x = b using a precomputed lower-triangular Cholesky factor L.
    /// </summary>
    public static double[] SolveCholesky(double[,] lower, double[] rhs)
    {
        int n = rhs.Length;
        var y = new double[n];
        for (int i = 0; i < n; i++)
        {
            double sum = rhs[i];
            for (int k = 0; k < i; k++)
                sum -= lower[i, k] * y[k];
            y[i] = sum / lower[i, i];
        }

        var x = new double[n];
        for (int i = n - 1; i >= 0; i--)
        {
            double sum = y[i];
            for (int k = i + 1; k < n; k++)
                sum -= lower[k, i] * x[k];
            x[i] = sum / lower[i, i];
        }

        return x;
    }

    /// <summary>
    /// Solves a symmetric positive-definite system A * x = b using Cholesky factorization with automatic
    /// fallback to Gaussian elimination with partial pivoting if Cholesky fails.
    /// </summary>
    public static double[] SolveSpd(double[,] matrix, double[] rhs)
    {
        if (TryFactorizeCholesky(matrix, out var lower))
            return SolveCholesky(lower, rhs);

        return Solve(matrix, rhs);
    }
}
