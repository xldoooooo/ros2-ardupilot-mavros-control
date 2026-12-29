// 两套离线演示共用的现场配对面板。状态仅在当前页面有效。
// 机端授权、地面站目标以及恢复派单分别确认，不与设备通信。
'use strict';

function createAircraftPairing(stations){
  const planes=[
    {id:'uav002',name:'主用机 A',domain:12,bound:'gcs001'},
    {id:'uav003',name:'主用机 B',domain:13,bound:'gcs002'},
    {id:'uav004',name:'备用机',domain:14,bound:'gcs001'},
    {id:'uav001',name:'新机',domain:11,bound:''},
    {id:'uav005',name:'待核对',domain:16,expected:15,bound:'gcs002'}
  ];
  // 额外车间使用各自的示例机，同一架飞机只有一个授权站。
  for(const s of stations){
    const n=Number((s.station||s.id).slice(2));
    s.ground='gcs'+String(n).padStart(3,'0');
    if(n<=2)s.target=n===1?'uav002':'uav003';
    else{
      s.target='uav'+String(n+3).padStart(3,'0');
      planes.push({id:s.target,name:'本站主机',domain:n+14,bound:s.ground});
    }
  }
  const plane=id=>planes.find(p=>p.id===id);
  const btn=(title,act,value,attr='')=>`<button type="button" data-act="${act}" data-value="${value}" ${attr}>${title}</button>`;
  let selected='uav004',step='idle',scanned=false;
  function select(id){
    selected=id;step='idle';
  }
  const former=(p,s)=>s.retired?.includes(p.bound);
  const permitted=(p,s)=>p&&!p.failed&&!p.expected&&(!p.bound||p.bound===s.ground||former(p,s));
  function hold(s){
    if(s.groundOffline)return '地面站离线';
    const p=plane(s.target);
    if(p.failed)return '飞机已停用';
    if(p.bound!==s.ground)return '待重新配对';
    return s.review?'待现场核验':'';
  }
  function availability(p,s){
    if(p.failed)return ['bad','故障停用'];
    if(p.expected)return ['bad','域号不符'];
    if(!p.bound)return ['warn','尚未绑定'];
    if(former(p,s))return ['warn','原站授权'];
    if(p.bound!==s.ground)return ['','其他站绑定'];
    if(p.id===s.target)return ['info','当前目标'];
    return ['good','可切换'];
  }
  function choice(s,p){
    const [color,label]=availability(p,s);
    const pair=p.bound!==s.ground;
    const action=(title,id,primary=true)=>btn(title,'maintain',id,primary?'class="primary"':'');
    let body='',buttons='',extra='';
    if(p.failed){
      body='故障机已在本站停用，机端原授权未远程改写。选择备用机或未绑定的新机继续。旧机修复后需另行核验。';
    }else if(p.expected)body='通告与登记档案（域 '+p.expected+'）不一致。请核对编号及配置，禁止自动改域。';
    else if(!permitted(p,s))body='此飞机已授权其他地面站，本站仅可查看。';
    else if(step==='confirm'){
      body=pair?'请核对机身编号和维护权限。只更新这架飞机的授权，本站目标保持不变。':
        '确认原机已停用或安全停放，目标机已落地、未解锁，无任务及有效租约。本站将使用目标机的通信域。';
      extra=`<p class="question">${pair?'机端授权　'+(p.bound||'无')+' → '+s.ground:'本站目标　'+s.target+' → '+p.id}</p>`;
      buttons=action('取消','idle',false)+action(pair?'模拟确认配对':'模拟确认换机','commit');
    }else if(step==='resume'){
      body=(s.review==='ground'?'确认已从原硬盘人工读取所需配置，核对本站编号、地图和航线。':'确认故障机已隔离，已人工核对备用机配置、地图和标定。')+'确认现场无在途任务及有效租约。';
      extra=`<p class="question">${s.ground} → ${s.target}　·　Domain ${p.domain}</p>`;
      buttons=action('取消','idle',false)+action('确认核验并恢复派单','finish');
    }else if(pair){
      body=former(p,s)?'该机仍授权本站已更换的旧设备。确认旧站隔离后，通过现场维护权限重绑到新设备。':'首次配对需要机端维护权限。发现通告只提供线索。';
      buttons=action(former(p,s)?'重新授权本站':'模拟机端配对','confirm');
    }else if(step==='checked'||step==='switched'){
      body=step==='switched'?'已切换到 '+p.id+'。平台继续使用 '+(s.station||s.id)+'，历史记录不变。':'已只读核对编号、授权和通信域，未申请飞行租约。';
      extra='<p class="done">'+(step==='switched'?'模拟换机完成':'核对通过')+' · Domain '+p.domain+'</p>';
      if(s.target!==p.id)buttons=action('设为本站目标','confirm');
      else if(s.review)buttons=action('现场核验','resume');
    }else{
      body=step==='paired'?'已回读本站授权。请继续核对，当前目标为 '+s.target+'。':p.id===s.target?'这是本站当前目标。可只读核对机端配置。':'这架飞机已授权本站。请先核对机身标签和机端配置。';
      buttons=action('只读核对','checked');
    }
    return `<div class="panel decision" aria-live="polite">
      <div class="spaced"><h2>${p.id} · ${p.name}</h2><span class="tag ${color}">${label}</span></div>
      <div class="compact-list"><div class="spaced"><span>本站编号</span><b>${s.ground}</b></div>
      <div class="spaced"><span>机端授权</span><b>${p.bound||'无'}</b></div>
      <div class="spaced"><span>ROS Domain</span><b>${p.domain}</b></div></div>
      <div class="rule"></div><p>${body}</p>${extra}<div class="actions">${buttons}</div></div>`;
  }
  function panel(s){
    const current=plane(s.target);
    const list=planes.filter(p=>p.expected?scanned:p.id===s.target||p.bound===s.ground||former(p,s)||['uav001','uav002','uav003','uav004'].includes(p.id));
    const rows=list.map(p=>{
      const [color,label]=availability(p,s);
      return btn(`<b>${p.id}<small>${p.name}</small></b><span>${p.domain}</span><span>${p.bound||'—'}</span><span class="tag ${color}">${label}</span>`,
        'plane',p.id,`class="device-row" aria-pressed="${p.id===selected}"`);
    }).join('');
    const note=hold(s)?'派单暂停 · '+hold(s)+'。请核对飞机和现场配置。':scanned?'新发现 uav005，域号不符，已禁止切换。':'模拟发现只更新列表。请选择飞机核对，配对后须单独切换目标。';
    return `<div class="pairing"><div class="panel">
      <div class="phead"><h2>现场飞机管理</h2><div class="actions">
       ${btn(scanned?'收起发现结果':'模拟发现飞机','scan','')}
       ${btn('模拟 '+current.id+' 故障','fault','',current.failed?'disabled':'')}</div></div>
      <div class="device-row heading"><span>飞机编号</span><span>Domain</span><span>绑定站</span><span>本站可用性</span></div>
      ${rows}<div class="device-note">${note}</div></div>
      ${choice(s,plane(selected))}</div>`;
  }
  // 故障机可以离线，停用记录不等于已修改故障机上的授权。
  function perform(s,act,value){
    if(s.groundOffline)return;
    if(act==='plane'){select(value);return;}
    if(act==='scan'){scanned=!scanned;select(scanned?'uav005':s.target);return;}
    if(act==='fault'){
      plane(s.target).failed=true;
      s.review=s.review||'aircraft';
      select(s.target);
      return;
    }
    const p=plane(selected);
    if(act!=='maintain'||!permitted(p,s))return;
    if(value==='confirm'){
      if(p.bound!==s.ground||(step==='checked'&&s.target!==p.id))step='confirm';
    }else if(value==='commit'&&step==='confirm'){
      if(p.bound!==s.ground){p.bound=s.ground;step='paired';}
      else{s.target=p.id;step='switched';}
    }else if(value==='resume'&&s.review&&s.target===p.id&&['checked','switched'].includes(step)){
      step='resume';
    }else if(value==='finish'&&step==='resume'&&s.target===p.id&&p.bound===s.ground){
      s.review='';step='idle';
    }else if(value==='idle'||(value==='checked'&&p.bound===s.ground))step=value;
  }
  return {plane,hold,panel,perform,select};
}
