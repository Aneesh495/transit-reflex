//! Manual play of the original fictional corridor. No external target, adapter, automation or network.
use serde_json::json;
use tr_gen::ChunkGenerator;
use tr_world::{step_world, Action, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};
#[cfg(target_arch="wasm32")]
use wasm_bindgen::prelude::*;

const CAP:u64=3600;

#[cfg_attr(target_arch="wasm32", wasm_bindgen)]
pub struct Corridor { world:WorldState, generator:ChunkGenerator, actions:Vec<u8> }

fn difficulty(v:u8)->Result<DifficultyStratum,String>{
    match v {0=>Ok(DifficultyStratum::Calm),1=>Ok(DifficultyStratum::Standard),
        2=>Ok(DifficultyStratum::Adversarial),3=>Ok(DifficultyStratum::DualFeasible),_=>Err("Invalid difficulty".into())}
}

#[cfg_attr(target_arch="wasm32", wasm_bindgen)]
impl Corridor{
    #[cfg_attr(target_arch="wasm32", wasm_bindgen(constructor))]
    pub fn new(seed:u32,stratum:u8)->Result<Corridor,String>{
        let config=WorldConfig::default();
        let d=difficulty(stratum)?;
        let theme=ThemeVariant::ALL[(seed as usize)%ThemeVariant::ALL.len()];
        let mut world=WorldState::new(seed as u64,d,theme,config.clone());
        let generator=ChunkGenerator::new(seed as u64,d,config);
        generator.ensure_horizon(&mut world);
        Ok(Corridor{world,generator,actions:Vec::new()})
    }
    pub fn advance(&mut self,code:u8)->Result<bool,String>{
        let action=Action::from_u8(code).ok_or("Unknown manual action")?;
        if self.world.clock.tick>=CAP||!self.world.player.alive{return Ok(false);}
        self.generator.ensure_horizon(&mut self.world);
        step_world(&mut self.world,action);
        self.world.prune_behind();
        self.actions.push(code);
        Ok(self.world.player.alive&&self.world.clock.tick<CAP)
    }
    pub fn snapshot(&self)->String{
        let w=&self.world;let z=w.player.pos.z;
        let obstacles:Vec<_>=w.obstacles.iter().filter(|o|o.active&&o.bounds.max.z>=z-4.&&o.bounds.min.z<=z+72.).collect();
        let coins:Vec<_>=w.coins.iter().filter(|c|!c.collected&&c.pos.z>=z-4.&&c.pos.z<=z+72.).collect();
        let surfaces:Vec<_>=w.surfaces.iter().filter(|s|s.z_end>=z-4.&&s.z_start<=z+72.).collect();
        let forks:Vec<_>=w.forks.iter().filter(|s|s.z_end>=z-4.&&s.z_start<=z+72.).collect();
        json!({"seed":w.seed,"theme":w.theme,"difficulty":w.stratum,"tick":w.clock.tick,
          "player":w.player,"obstacles":obstacles,"coins":coins,"surfaces":surfaces,"forks":forks,
          "hash":w.state_hash_hex(),"limit":CAP,"done":w.clock.tick>=CAP||!w.player.alive}).to_string()
    }
    pub fn receipt(&self)->String{
        json!({"format":"transit-local-manual-v1","seed":self.world.seed,"difficulty":self.world.stratum,
          "theme":self.world.theme,"actions":self.actions,"tick":self.world.clock.tick,
          "finalHash":self.world.state_hash_hex(),"player":self.world.player}).to_string()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn browser_manual_matches_native_and_restarts_identically(){
        let mut a=Corridor::new(12,0).unwrap();
        let mut b=Corridor::new(12,0).unwrap();
        assert!(!a.world.obstacles.is_empty());
        for code in [1,0,0,0,3,0,0,4,0,0,2,0]{
            assert_eq!(a.advance(code).unwrap(),b.advance(code).unwrap());
        }
        assert_eq!(a.world.state_hash_hex(),b.world.state_hash_hex());
        assert_eq!(a.world.clock.tick,12);
        assert_eq!(a.actions.len(),12);
        assert!(a.advance(9).is_err());
        let snap:serde_json::Value=serde_json::from_str(&a.snapshot()).unwrap();
        assert_eq!(snap["tick"],12);
        assert_eq!(snap["hash"],a.world.state_hash_hex());
    }
}
