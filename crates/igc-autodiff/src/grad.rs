//! The result of a reverse pass.

use crate::var::Var;

/// Adjoints for every operation recorded up to the differentiated output.
///
/// Indexed by tape node, not by any user-facing name, so the only way to read a
/// value out is to present the [`Var`] you want it for. That is deliberate: it
/// makes it impossible to mix up the order of a parameter vector, which is the
/// most common and most silent bug in hand-rolled gradient code.
#[derive(Debug, Clone, Default)]
pub struct Gradients {
    adjoint: Vec<f64>,
}

impl Gradients {
    pub(crate) fn new(adjoint: Vec<f64>) -> Self {
        Self { adjoint }
    }

    pub(crate) fn empty() -> Self {
        Self {
            adjoint: Vec::new(),
        }
    }

    /// The partial derivative of the differentiated output with respect to `v`.
    ///
    /// Zero for a constant, and zero for a variable the output does not depend
    /// on — including one created *after* the output was computed, since the
    /// reverse pass stops at the output's own node. Both are honest answers:
    /// the derivative really is zero.
    pub fn wrt(&self, v: Var) -> f64 {
        match self.adjoint.get(v.node() as usize) {
            Some(g) => *g,
            None => 0.0,
        }
    }

    /// Gradients for a whole parameter vector, in the order given.
    pub fn wrt_all(&self, vars: &[Var]) -> Vec<f64> {
        vars.iter().map(|v| self.wrt(*v)).collect()
    }

    /// Euclidean norm over the given variables — the usual convergence test for
    /// a shape optimiser.
    pub fn norm(&self, vars: &[Var]) -> f64 {
        vars.iter()
            .map(|v| self.wrt(*v).powi(2))
            .sum::<f64>()
            .sqrt()
    }

    /// Largest absolute component over the given variables.
    pub fn max_abs(&self, vars: &[Var]) -> f64 {
        vars.iter().map(|v| self.wrt(*v).abs()).fold(0.0, f64::max)
    }

    /// Whether every recorded adjoint is finite.
    ///
    /// Worth checking before an optimiser step: a single NaN gradient, usually
    /// from a degenerate triangle whose normal was normalised, will otherwise
    /// propagate into every vertex on the next update and destroy the mesh.
    pub fn is_finite(&self) -> bool {
        self.adjoint.iter().all(|g| g.is_finite())
    }

    /// Number of recorded adjoints, i.e. the tape length at the output.
    pub fn len(&self) -> usize {
        self.adjoint.len()
    }

    pub fn is_empty(&self) -> bool {
        self.adjoint.is_empty()
    }
}
