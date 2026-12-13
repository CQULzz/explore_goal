    if (const char* d=std::getenv("AEDE_R1_LOG")){
      static int counter=0;
      const auto &u=result.m4_result.unlock_result;
      FILE* f=std::fopen((std::string(d)+"/"+std::to_string(++counter)+".txt").c_str(),"wx");
      if(!f)throw std::runtime_error("AEDE R1 failed");
      const auto& m=*frame->map;
      auto pose=[&](Pose2 p){ std::fprintf(f," %.14g %.14g %.14g",p.x,p.y,p.yaw); };
      auto vec=[&](const auto& v){std::fprintf(f," %zu",v.size());for(auto x:v)std::fprintf(f," %d",int(x));};
      auto path=[&](int id,int idx,const auto& tr){std::fprintf(f,"TR %d %d",id,idx);for(auto p:tr)pose(p);std::fprintf(f,"\n");};
      std::fprintf(f,"F %.9f %.9f %.12g %.12g %.12g %d %d %d %d",now,m.stamp,m.resolution,m.center_x,m.center_y,result.m5_decision.selected_candidate_id,metrics_.search_timeout_count,metrics_.filtered_by_return_check_count,metrics_.round_trip_feasible_count);
      pose(anchor_);std::fprintf(f,"\n");
      for(auto& c:candidates){
        std::fprintf(f,"Q %d %.10g %.10g %.10g",c.viewpoint_id,c.position.x,c.position.y,c.position.z);vec(c.covered_ground_cells);vec(c.covered_frontier_cells);std::fprintf(f,"\n");
      }
      for(auto& c:result.m3_graph.audits()){
        std::fprintf(f,"A %d %d %d %s\n",c.viewpoint_id,c.round_trip_feasible,c.resolvable_for_m4,c.summary_reason.c_str());
        if(c.round_trip_feasible){path(c.viewpoint_id,0,result.m3_graph.edgeById(c.outbound_edge_id)->trajectory);path(c.viewpoint_id,1,result.m3_graph.edgeById(c.return_edge_id)->trajectory);}
      }
      for(auto& e:u.cluster_evaluations){
        std::fprintf(f,"K %d %.8g %d",e.cluster_id,e.unlocked_potential_gain_n,e.suppressed);
        vec(e.newly_unlocked_viewpoint_ids);vec(e.cluster.blocked_viewpoint_ids);
        for(auto& c:e.cluster.cells)std::fprintf(f," %d",c.row*m.cols+c.col);
        std::fprintf(f,"\n");
      }
      for(auto& c:result.m4_result.supplement_candidates)if(!c.from_existing_candidate){
        path(c.synthetic_viewpoint_id,0,c.verified_outbound_trajectory);path(c.synthetic_viewpoint_id,1,c.verified_return_trajectory);
      }
      for(auto& s:result.m5_decision.candidate_records){
        std::fprintf(f,"B %d %d %d %d %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g",s.candidate_id,s.target_cluster_id,s.eligible,s.selected,s.direct_gain_g,s.visible_ratio_r,s.unlocked_gain_n,s.outbound_seconds,s.return_seconds,s.total_seconds_denominator,s.score,s.target_position.x,s.target_position.y);
        pose(s.arrival_pose);std::fprintf(f," %s\n",s.rejection_reason.c_str());
      }
      std::fclose(f);
      if(!u.cluster_evaluations.empty() || counter%5==1){
        FILE* b=std::fopen((std::string(d)+"/"+std::to_string(counter)+".bin").c_str(),"wx");
        if(!b)throw std::runtime_error("AEDE R1 grid");
        auto wr=[&](auto& v){if(v.size()!=size_t(m.rows*m.cols))throw std::runtime_error("grid dimension");std::fwrite(v.data(),sizeof(v[0]),v.size(),b);};
        for(auto& p:m.probabilities)wr(p);
        wr(m.valid);wr(m.physical_valid);wr(frame->visibility.known_obstacle);wr(frame->visibility.observed_ground);wr(frame->visibility.known_elevation_m);
        std::fclose(b);
      }
    }
