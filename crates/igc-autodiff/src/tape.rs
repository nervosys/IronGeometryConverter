//! The reverse-mode tape: a linear record of every differentiable operation.
//!
//! ## Shape of the record
//!
//! Each recorded operation stores at most two parents and the local partial
//! derivative with respect to each. That is enough for the whole trait, because
//! every method on [`Scalar`] is unary or binary, and it keeps a node at a fixed
//! 24 bytes — which matters when a single smoothing pass over a million-vertex
//! mesh records tens of millions of them.
//!
//! Because the tape is append-only and a node's parents always have smaller
//! indices than the node itself, the reverse pass is a single backwards scan
//! with no graph traversal, no sorting and no allocation beyond one adjoint
//! vector.
//!
//! ## Constants never reach it
//!
//! A [`Var`] built from a literal carries the sentinel index [`NO_NODE`], and an
//! operation whose operands are all sentinels produces another sentinel. So
//! arithmetic that does not descend from a declared variable records nothing at
//! all: running an ordinary, gradient-free algorithm at `Var` costs a little
//! arithmetic and *zero* tape. This is what makes it reasonable for the engine
//! to be generic over the scalar type everywhere rather than only in the places
//! someone expected to differentiate.
//!
//! ## Scoping, and why streaming needs it
//!
//! The tape grows for as long as you record, which is a problem for the one
//! workload IronGeometryConverter cares most about: differentiating a loss over a mesh
//! too large to fit in memory, chunk by chunk. [`TapeScope`] bounds it. A scope
//! remembers the tape length at entry and truncates back to it on drop, so a
//! per-chunk scope keeps peak tape proportional to the *chunk*, not the model.
//!
//! [`Scalar`]: crate::Scalar
//! [`Var`]: crate::Var

use crate::grad::Gradients;
use std::cell::RefCell;

/// The parent index used by a node with no parent in that slot.
///
/// Also the index carried by constants, which is what lets one comparison
/// serve both "this operand is absent" and "this operand has no derivative".
pub const NO_NODE: u32 = u32::MAX;

/// One recorded operation: up to two parents and the local partials.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Node {
    pub(crate) dep: [u32; 2],
    pub(crate) partial: [f64; 2],
}

impl Node {
    const LEAF: Node = Node {
        dep: [NO_NODE, NO_NODE],
        partial: [0.0, 0.0],
    };
}

/// A per-thread record of differentiable operations.
///
/// Held in thread-local storage rather than passed around explicitly. The
/// alternative — every [`Var`] borrowing a tape — would put a lifetime on every
/// geometry type in the engine, which would then infect every buffer, every
/// scene node and every file reader. The cost of the thread-local is that a
/// gradient computation cannot span threads; the benefit is that
/// `Mesh<Var>` is spelled exactly like `Mesh<f64>`.
///
/// [`Var`]: crate::Var
pub struct Tape {
    nodes: Vec<Node>,
}

thread_local! {
    static TAPE: RefCell<Tape> = const { RefCell::new(Tape { nodes: Vec::new() }) };
}

/// How much has been recorded, for diagnostics and for deciding when to
/// checkpoint a long-running optimisation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TapeStats {
    /// Number of recorded operations.
    pub nodes: usize,
    /// Approximate resident bytes of the node array.
    pub bytes: usize,
}

impl Tape {
    /// Open a scope that reclaims everything recorded inside it.
    ///
    /// Scopes nest. Each remembers the tape length at entry and truncates back
    /// to it on drop, so an inner scope never disturbs an outer one's nodes.
    ///
    /// Vars created inside a scope must not outlive it — their node indices are
    /// reused by whatever is recorded next, so reading a gradient for one
    /// afterwards would silently return another operation's derivative. The
    /// guard therefore exists to be *dropped at a chunk boundary*, once the
    /// gradients of interest have been read out into ordinary `f64`s.
    pub fn scope() -> TapeScope {
        TapeScope {
            restore_to: Self::len(),
        }
    }

    /// Record a new independent variable.
    pub(crate) fn push_leaf() -> u32 {
        TAPE.with_borrow_mut(|t| {
            let idx = t.nodes.len() as u32;
            t.nodes.push(Node::LEAF);
            idx
        })
    }

    /// Record `f(a)` given `df/da`.
    ///
    /// A constant operand short-circuits to a constant result: there is nothing
    /// downstream to receive an adjoint, so recording would only waste memory.
    pub(crate) fn push_unary(dep: u32, partial: f64) -> u32 {
        if dep == NO_NODE {
            return NO_NODE;
        }
        TAPE.with_borrow_mut(|t| {
            let idx = t.nodes.len() as u32;
            t.nodes.push(Node {
                dep: [dep, NO_NODE],
                partial: [partial, 0.0],
            });
            idx
        })
    }

    /// Record `f(a, b)` given `df/da` and `df/db`.
    pub(crate) fn push_binary(dep0: u32, partial0: f64, dep1: u32, partial1: f64) -> u32 {
        match (dep0 == NO_NODE, dep1 == NO_NODE) {
            (true, true) => NO_NODE,
            (false, true) => Self::push_unary(dep0, partial0),
            (true, false) => Self::push_unary(dep1, partial1),
            (false, false) => TAPE.with_borrow_mut(|t| {
                let idx = t.nodes.len() as u32;
                t.nodes.push(Node {
                    dep: [dep0, dep1],
                    partial: [partial0, partial1],
                });
                idx
            }),
        }
    }

    /// Number of recorded operations.
    pub fn len() -> usize {
        TAPE.with_borrow(|t| t.nodes.len())
    }

    pub fn is_empty() -> bool {
        Self::len() == 0
    }

    pub fn stats() -> TapeStats {
        let nodes = Self::len();
        TapeStats {
            nodes,
            bytes: nodes * size_of::<Node>(),
        }
    }

    /// Discard the entire tape.
    ///
    /// Invalidates every outstanding [`Var`], so prefer [`Tape::scope`], which
    /// makes the invalidation boundary explicit and lexical.
    ///
    /// [`Var`]: crate::Var
    pub fn clear() {
        TAPE.with_borrow_mut(|t| t.nodes.clear());
    }

    /// Propagate a unit adjoint backwards from `root`.
    ///
    /// Nodes recorded *after* `root` cannot influence it, so the scan starts at
    /// `root` rather than at the end of the tape. That is what makes it cheap to
    /// differentiate several intermediate quantities of one long computation
    /// without re-running it.
    pub(crate) fn backward(root: u32) -> Gradients {
        TAPE.with_borrow(|t| {
            if root == NO_NODE {
                // A constant: the gradient is zero with respect to everything,
                // which is a legitimate answer rather than an error. It happens
                // whenever a loss turns out not to depend on its parameters,
                // and reporting it as zero lets the caller notice that.
                return Gradients::empty();
            }
            let root = root as usize;
            let mut adjoint = vec![0.0f64; root + 1];
            adjoint[root] = 1.0;

            for i in (0..=root).rev() {
                let a = adjoint[i];
                if a == 0.0 {
                    continue;
                }
                let node = t.nodes[i];
                for slot in 0..2 {
                    let dep = node.dep[slot];
                    if dep != NO_NODE {
                        adjoint[dep as usize] += a * node.partial[slot];
                    }
                }
            }
            Gradients::new(adjoint)
        })
    }
}

/// A lexical bound on tape growth. See [`Tape::scope`].
#[must_use = "the scope reclaims tape memory when dropped; binding it to `_` drops it immediately"]
pub struct TapeScope {
    restore_to: usize,
}

impl TapeScope {
    /// Operations recorded since this scope opened.
    pub fn recorded(&self) -> usize {
        Tape::len().saturating_sub(self.restore_to)
    }
}

impl Drop for TapeScope {
    fn drop(&mut self) {
        TAPE.with_borrow_mut(|t| t.nodes.truncate(self.restore_to));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Scalar, Var};

    #[test]
    fn constant_arithmetic_records_nothing() {
        let _scope = Tape::scope();
        let before = Tape::len();

        let a = Var::from_f64(2.0);
        let b = Var::from_f64(3.0);
        let c = (a * b + a).sqrt().sin();

        assert_eq!(c.value(), (2.0f64 * 3.0 + 2.0).sqrt().sin());
        assert_eq!(Tape::len(), before, "constants must not reach the tape");
    }

    #[test]
    fn a_scope_reclaims_exactly_what_it_recorded() {
        let outer = Tape::scope();
        let x = Var::variable(1.0);
        let _ = x * x;
        let after_outer = Tape::len();

        {
            let inner = Tape::scope();
            let y = Var::variable(2.0);
            let _ = y * y * y;
            assert!(inner.recorded() > 0);
        }

        assert_eq!(Tape::len(), after_outer, "inner scope left nodes behind");
        assert!(outer.recorded() > 0);
    }

    #[test]
    fn backward_from_an_intermediate_ignores_later_nodes() {
        let _scope = Tape::scope();
        let x = Var::variable(3.0);
        let mid = x * x; // d(mid)/dx = 2x = 6
        let _later = mid * x; // recorded, but must not contribute

        let g = mid.backward();
        assert!((g.wrt(x) - 6.0).abs() < 1e-12);
    }

    #[test]
    fn gradient_of_a_constant_is_empty_rather_than_an_error() {
        let _scope = Tape::scope();
        let g = Var::from_f64(5.0).backward();
        assert_eq!(g.wrt(Var::variable(1.0)), 0.0);
    }
}
