use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, FluxCoin, Lane, WorldConfig};

/// Node in the Directed Acyclic Coin Opportunity Graph ordering upcoming visible coins in time/Z.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CoinDagNode {
    pub node_idx: usize,
    pub coin_id: u64,
    pub lane: Lane,
    pub z_m: f64,
    pub y_m: f64,
    pub value: u64,
    pub reachable_from_start: bool,
    pub blocked_by_fork: bool,
}

/// Transition edge connecting an earlier opportunity node `from` to `to` if lateral lane
/// transition timing is feasible within longitudinal gap `[z_from, z_to]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CoinDagEdge {
    pub from: usize,
    pub to: usize,
    pub lateral_hops: u8,
    pub margin_secs: f64,
}

/// Complete longest-path coin collection vs conflict analysis report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CoinDagAnalysis {
    pub nodes: Vec<CoinDagNode>,
    pub edges: Vec<CoinDagEdge>,
    pub max_reachable_coin_chain: usize,
    pub conflicting_chain_coins: usize,
    pub recommended_next_lane: Lane,
}

/// Builds a time-ordered DAG over visible coins checking whether lateral speed constraints allow
/// chaining consecutive coins without crossing blocked fork seams.
pub fn analyze_coin_opportunity_dag(
    obs: &StructuredObs,
    cfg: &WorldConfig,
) -> CoinDagAnalysis {
    let mut visible: Vec<_> = obs
        .coins
        .iter()
        .filter(|c| c.pos.z >= obs.player_pos.z + 0.5)
        .collect();
    visible.sort_by(|a, b| a.pos.z.total_cmp(&b.pos.z));

    let switch_secs = (cfg.lane_switch_ticks as f64) * cfg.dt_secs;
    let v_fwd = obs.player_vel.z.clamp(cfg.v_fwd_min, cfg.v_fwd_max);

    let mut nodes = Vec::with_capacity(visible.len());
    for (idx, c) in visible.iter().enumerate() {
        let hops = ((c.lane.0 as i8) - (obs.target_lane.0 as i8)).abs() as f64;
        let dz = c.pos.z - obs.player_pos.z;
        let dt_avail = dz / v_fwd;
        let fork_blocked = obs.forks.iter().any(|f| {
            let dir = (c.lane.0 as i8) - (obs.target_lane.0 as i8);
            dir != 0 && f.blocks_transition(obs.player_pos.z, obs.target_lane, dir.signum())
        });
        nodes.push(CoinDagNode {
            node_idx: idx,
            coin_id: c.id,
            lane: c.lane,
            z_m: c.pos.z,
            y_m: c.pos.y,
            value: 10,
            reachable_from_start: !fork_blocked && dt_avail >= hops * switch_secs * 0.85,
            blocked_by_fork: fork_blocked,
        });
    }

    let mut edges = Vec::new();
    for i in 0..nodes.len() {
        for j in (i + 1)..nodes.len() {
            let dz = nodes[j].z_m - nodes[i].z_m;
            if dz <= 0.2 {
                continue;
            }
            let hops = ((nodes[j].lane.0 as i8) - (nodes[i].lane.0 as i8)).abs() as u8;
            let req_t = (hops as f64) * switch_secs;
            let avail_t = dz / v_fwd;
            let margin = avail_t - req_t;
            if margin >= -0.05 {
                edges.push(CoinDagEdge {
                    from: i,
                    to: j,
                    lateral_hops: hops,
                    margin_secs: margin,
                });
            }
        }
    }

    // Topological longest-path computation (nodes are sorted by strictly non-decreasing Z).
    let n = nodes.len();
    let mut dp = vec![0usize; n];
    for i in 0..n {
        if nodes[i].reachable_from_start {
            dp[i] = 1;
        }
    }
    for e in &edges {
        if dp[e.from] > 0 && dp[e.from] + 1 > dp[e.to] {
            dp[e.to] = dp[e.from] + 1;
        }
    }

    let max_chain = dp.iter().copied().max().unwrap_or(0);
    let rec_lane = nodes
        .iter()
        .enumerate()
        .filter(|(i, n)| n.reachable_from_start && dp[*i] > 0)
        .max_by_key(|(i, _)| dp[*i])
        .map(|(_, n)| n.lane)
        .unwrap_or(obs.target_lane);

    let conflicting = obs
        .coins
        .iter()
        .filter(|c| format!("{:?}", c.placement).contains("Conflict"))
        .count();

    let _ = (Action::None, std::marker::PhantomData::<FluxCoin>);
    CoinDagAnalysis {
        nodes,
        edges,
        max_reachable_coin_chain: max_chain,
        conflicting_chain_coins: conflicting,
        recommended_next_lane: rec_lane,
    }
}
