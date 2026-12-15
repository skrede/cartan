# Inverse Kinematics Methods

**Inverse kinematics (IK)** is the problem of finding joint angles
$\theta \in \mathbb{R}^n$ such that the forward kinematics maps to a desired
end-effector pose $T_d \in SE(3)$. Formally, given the PoE forward kinematics
$T(\theta) = e^{[\mathcal{S}_1]\theta_1} \cdots e^{[\mathcal{S}_n]\theta_n} M$,
find $\theta$ satisfying $T(\theta) = T_d$
[1, Ch. 6, p. 217].

Unlike forward kinematics (which has a unique closed-form solution), inverse
kinematics may have zero, one, or infinitely many solutions, and generally
requires iterative numerical methods.

Cartan provides five iterative IK solve policies: Damped Least Squares
(`dls`), Levenberg-Marquardt (`lm`), projected Levenberg-Marquardt
(`projected_lm`), Newton-Raphson with an Armijo line search (`newton_raphson`),
and L-BFGS-B (`lbfgsb`). All operate on the body-frame error twist and expose a
cooperative `step()` interface.

## The IK Problem

### Error Twist Formulation

Rather than solving $T(\theta) = T_d$ directly, IK is formulated as
minimizing an error twist. The **body-frame error twist** is
[1, Sec. 6.2.2, p. 228]:

$$
\xi_b = \log\!\left(T(\theta)^{-1} \, T_d\right) \in \mathbb{R}^6
$$

This is the se(3) logarithm of the relative transformation between the
current and target poses, expressed in the body frame. When
$\lVert \xi_b \rVert = 0$, the end-effector is at the target.

The error twist naturally separates into angular and linear components:

$$
\xi_b = \begin{bmatrix} \xi_\omega \\ \xi_v \end{bmatrix}, \qquad \xi_\omega \in \mathbb{R}^3, \; \xi_v \in \mathbb{R}^3
$$

where $\lVert \xi_\omega \rVert$ measures orientation error and
$\lVert \xi_v \rVert$ measures position error.

### Linearization

For small joint updates $\Delta\theta$, the first-order Taylor expansion of
the error twist gives [1, Eq. 6.4, p. 226]:

$$
\xi_b \approx J_b(\theta) \, \Delta\theta
$$

where $J_b(\theta)$ is the body Jacobian. This linearization is the foundation
for all Newton-type IK methods.

## Newton-Raphson IK

The simplest iterative approach solves the linearized system directly
[1, Eq. 6.6, p. 228]:

$$
\Delta\theta = J_b^\dagger \, \xi_b
$$

where $J_b^\dagger$ is the Moore-Penrose pseudoinverse (or the true inverse
when $J_b$ is square and full-rank). The joint update is applied as
$\theta \leftarrow \theta + \Delta\theta$.

**Properties:**
- **Quadratic convergence** near the solution (when the Jacobian is well-conditioned)
- **No damping:** Diverges or produces huge joint velocities near singularities
- **In Cartan:** the `newton_raphson` policy takes this undamped Gauss-Newton step, globalized by a backtracking Armijo line search; `dls` and `lm` add damping instead

With a weight $W = \mathrm{diag}(w)$ other than the identity, `newton_raphson`
minimizes $\frac{1}{2} \lVert W \xi_b \rVert^2$ and solves the normal equations of
that residual, in which $J_l^{-1}$ is the inverse left Jacobian of SE(3), the
derivative of the logarithm, and $\epsilon$ is a small constant that keeps the
matrix invertible:

$$
(A^\top A + \epsilon I)\,\Delta\theta = A^\top W \xi_b, \qquad A = W J_l^{-1}(\xi_b)\, J_b
$$

## Damped Least Squares (DLS)

### Derivation

The DLS method replaces the pseudoinverse with a regularized solution.
Instead of minimizing $\lVert J_b \Delta\theta - \xi_b \rVert^2$, DLS
minimizes [7, Eq. 3.56, p. 141]:

$$
\min_{\Delta\theta} \; \lVert J_b \Delta\theta - \xi_b \rVert^2 + \lambda^2 \lVert \Delta\theta \rVert^2
$$

The closed-form solution is [7, Eq. 3.55, p. 141]:

$$
\Delta\theta = J_b^\top (J_b J_b^\top + \lambda^2 I)^{-1} \xi_b
$$

or equivalently:

$$
\Delta\theta = (J_b^\top J_b + \lambda^2 I)^{-1} J_b^\top \xi_b
$$

### Role of the Damping Parameter

The damping factor $\lambda$ controls the trade-off between convergence speed
and robustness near singularities:

- **$\lambda \to 0$:** Recovers the undamped pseudoinverse (fast but unstable near singularities)
- **$\lambda$ large:** Step approaches the gradient descent direction $J_b^\top \xi_b$ (slow but stable)

### SVD-Based Adaptive Damping (Nakamura)

Cartan's `dls` policy uses Nakamura's adaptive damping scheme. The body
Jacobian is decomposed via SVD: $J_b = U \Sigma V^\top$. The damping factor
adapts based on the smallest singular value $\sigma_{\min}$:

$$
\lambda^2 = \begin{cases}
\lambda_{\max}^2 \left(1 - \left(\frac{\sigma_{\min}}{\sigma_0}\right)^2 \right) & \text{if } \sigma_{\min} < \sigma_0 \\
0 & \text{otherwise}
\end{cases}
$$

where $\sigma_0$ is the singularity threshold. The damped pseudoinverse step
becomes:

$$
\Delta\theta = V \, \text{diag}\!\left(\frac{\sigma_i}{\sigma_i^2 + \lambda^2}\right) U^\top \xi_b
$$

This smoothly increases damping as the robot approaches a singularity, avoiding
discontinuities in joint velocities.

### Cartan Implementation

```
dls<Chain, LimitsPolicy>
```

- **Setup:** `setup(chain, target, q0, criteria)` -- initializes with chain, target pose, seed, and convergence criteria
- **Step:** `step(chain, n)` -- advances up to `n` work units of Newton-Raphson iteration with adaptive DLS damping, returning a `step_result`
- **Diagnostics:** `condition_number()`, `manipulability()` -- optional values that monitor proximity to singularities: empty until an iteration has measured them, and describing the Jacobian of the last completed step, not the one at `solution()`

## Levenberg-Marquardt (LM)

### Derivation

The Levenberg-Marquardt algorithm formulates IK as a nonlinear least-squares
problem: minimize $f(\theta) = \frac{1}{2} \lVert \xi_b(\theta) \rVert^2$.
The LM update solves:

$$
\Delta\theta = (J_b^\top J_b + \lambda I)^{-1} J_b^\top \xi_b
$$

Writing $H = J_b^\top J_b$ for the Gauss-Newton Hessian approximation and
$g = J_b^\top \xi_b$ for the gradient, each step solves the damped linear
system $(H + \lambda I)\,\Delta\theta = g$.

This interpolates between two regimes:

- **$\lambda \to 0$ (Gauss-Newton):** $\Delta\theta \approx (J_b^\top J_b)^{-1} J_b^\top \xi_b$ -- fast quadratic convergence near the solution
- **$\lambda \to \infty$ (gradient descent):** $\Delta\theta \approx \frac{1}{\lambda} \, J_b^\top \xi_b$ -- small, safe steps in the steepest descent direction

The damping term is the identity matrix $\lambda I$ (Levenberg's original
form), so the same $\lambda$ regularizes every direction uniformly, exactly
as in DLS. This keeps the damped normal-equation matrix symmetric positive
definite and solvable by a Cholesky ($LDL^\top$) factorization.

### Gain Ratio and Lambda Update

The quality of each step is evaluated via the **gain ratio** (Nielsen, 1999):

$$
\rho = \frac{f(\theta) - f(\theta + \Delta\theta)}{L(\mathbf{0}) - L(\Delta\theta)}
$$

where the numerator is the actual reduction in error and the denominator is
the predicted reduction from the linearized model
$L(\Delta\theta) = \frac{1}{2}\lVert J_b \Delta\theta - \xi_b \rVert^2 + \frac{\lambda}{2}\lVert \Delta\theta \rVert^2$.

The lambda update rule:

- **$\rho > 0$ (step accepted):** $\lambda \leftarrow \lambda \cdot \max\!\left(\tfrac{1}{3}, \, 1 - (2\rho - 1)^3\right)$, $\nu \leftarrow 2$
- **$\rho \leq 0$ (step rejected):** $\lambda \leftarrow \lambda \cdot \nu$, $\nu \leftarrow 2\nu$

This trust-region strategy automatically adapts the damping: good steps reduce
$\lambda$ (more aggressive), poor steps increase $\lambda$ (more conservative).

### Cartan Implementation

```
builtin_lm<Chain, LimitsPolicy>   // also available as the alias lm<Chain, LimitsPolicy>
```

- **Setup:** `setup(chain, target, q0, criteria)` -- initializes lambda from $\lambda_0 \cdot \max(\text{diag}(J_b^\top J_b))$ (Nielsen initialization)
- **Step:** `step(chain, n)` -- advances up to `n` LM iterations with gain ratio evaluation and lambda update, returning a `step_result`
- **Diagnostic:** `lambda()` -- current damping parameter

## Box-Constrained Solvers

When joint limits must hold throughout the iteration rather than be enforced
after it, IK becomes a bound-constrained problem:

$$
\min_\theta \; \frac{1}{2} \lVert \xi_b(\theta) \rVert^2 \qquad \text{subject to} \qquad \theta_{\min} \leq \theta \leq \theta_{\max}
$$

where $\theta_{\min}, \theta_{\max}$ are the joint position limits. Two native
policies solve it directly:

- `projected_lm` keeps the iterate inside the joint box by active-set
  projection within the step, with an optional dogleg trust-region step.
- `lbfgsb` identifies the active set through the generalized Cauchy point and
  then minimizes over the free variables [6].

`examples/nlopt_policy/` shows how to wrap an external optimizer (NLopt SLSQP
and BOBYQA) as a solve policy; it is an example, not part of the library.

## Convergence Criteria

IK convergence is checked via separate angular and linear tolerances on the
body-frame error twist [1, Sec. 6.2.2, p. 228]:

$$
\lVert \xi_\omega \rVert < \epsilon_\omega \qquad \text{and} \qquad \lVert \xi_v \rVert < \epsilon_v
$$

Cartan uses the `convergence_criteria<Scalar>` struct:

| Parameter | Meaning | Default |
|-----------|---------|---------|
| `position_tol` | Linear error tolerance $\epsilon_v$ | $10^{-6}$ |
| `orientation_tol` | Angular error tolerance $\epsilon_\omega$ | $10^{-6}$ |
| `max_iterations_per_attempt` | Per-attempt iteration cap before `iteration_limit` | 100 |
| `max_total_work_units` | Runner-level total work-unit budget | 200 |

Separating angular and linear tolerances is essential because they have
different physical units (radians vs meters) and different magnitudes in
practice. A combined norm $\lVert \xi_b \rVert < \epsilon$ conflates the two,
making it difficult to set appropriate tolerances.

The tolerance defaults depend on the scalar type: `double` uses $10^{-6}$,
`float` uses $10^{-4}$, reflecting the difference in machine precision.

### Termination Conditions

Every solve policy reports status via `ik_status`:

| Status | Meaning |
|--------|---------|
| `converged` | Both angular and linear errors below tolerance |
| `iteration_limit` | Maximum iterations reached |
| `stalled` | Error not improving (within stall window) |
| `diverged` | Error exceeds divergence factor times initial error |
| `joint_limit_hit` | Converged pose is reachable only outside the joint limits |
| `aborted` | The caller aborted the solve |
| `not_initialized`, `dimension_mismatch`, `non_finite_input` | `setup()` was not called, or refused its arguments |
| `unsupported_configuration` | The characteristic length is zero, negative or not finite |

## Cartan's Tick-Based Architecture

Cartan's IK architecture is designed around **cooperative scheduling**. Each
solve policy is a passive object whose `step(chain, n)` method advances the
solve by up to `n` work units. The runner (not the policy) controls how work
units are allocated.

### The `solve_policy` Concept

Every solver satisfies the `solve_policy` concept:

<!-- cartan:unbuilt kind=sketch reason="the requires-clause parameters are elided, so the concept reads as its shape rather than as its declaration" -->
```cpp
concept solve_policy = requires(S& s, ...) {
    { s.setup(chain, target, q0, criteria) };
    { s.step(chain, int{}) } -> std::same_as<step_result<typename S::scalar_type>>;
    { s.converged() } -> std::convertible_to<bool>;
    { s.solution() };
    { s.error_norm() };
    { s.iterations() };
    { s.status() };
    { s.abort() };
};
```

The concept also requires the member types `chain_type`, `scalar_type`,
`limits_type`, and the `joints` count so the runner can specialize on the chain,
and requires them to agree: `chain_type` satisfies `chain`, `scalar_type` and
`joints` match the chain's, and `limits_type` can enforce the chain's limits on
its joint position (`limit_enforcement_policy`).

### Cooperative Scheduling

`basic_ik_runner<Policies...>` drives one or more policies. A single policy
gives a direct solve; several policies race cooperatively:

1. Each `step()` performs one round-robin across the active policies
2. The first policy to converge wins -- its solution is returned (for the speed objective)
3. Policies that stall or diverge are parked
4. The runner accumulates each policy's `step_result` work units against `max_total_work_units`

For multi-start, `restart_wrapper` wraps any inner policy: when the inner
policy stalls, diverges, or hits `max_iterations_per_attempt`, the wrapper
re-seeds from a Halton sequence and retries.

This architecture replaces TRAC-IK's thread-per-solver model. Instead of
spawning $O(N)$ threads, Cartan schedules $N$ policies cooperatively on a
single thread. Multiple IK queries can still run concurrently on separate
threads without internal thread proliferation.

See [API Reference](../api/ik.md) for solver and runner interfaces.
See [Jacobians](jacobians.md) for the body Jacobian used in all IK methods.

## Bibliography

[1] K. M. Lynch and F. C. Park, "Modern Robotics: Mechanics, Planning, and
Control," Cambridge University Press, 2017; pages refer to the 2019 preprint of
the updated first edition.

[2] Y. Nakamura, "Advanced Robotics: Redundancy and Optimization,"
Addison-Wesley, 1991.

[3] H. B. Nielsen, "Damping Parameter in Marquardt's Method," Technical
Report IMM-REP-1999-05, Technical University of Denmark, 1999.

[4] K. Levenberg, "A Method for the Solution of Certain Non-Linear Problems
in Least Squares," *Quarterly of Applied Mathematics*, vol. 2, no. 2,
pp. 164--168, 1944.

[5] D. W. Marquardt, "An Algorithm for Least-Squares Estimation of Nonlinear
Parameters," *Journal of the Society for Industrial and Applied Mathematics*,
vol. 11, no. 2, pp. 431--441, 1963.

[6] R. H. Byrd, P. Lu, J. Nocedal and C. Zhu, "A Limited Memory Algorithm for
Bound Constrained Optimization," *SIAM Journal on Scientific Computing*,
vol. 16, no. 5, pp. 1190--1208, 1995.

[7] B. Siciliano, L. Villani, G. Oriolo, and A. De Luca, "Foundations of
Robotics," Springer, 2025.
