#!/usr/bin/env bash

map="./data/random-32/random-32-32-10.map"
scendir="./data/random-32/lorr-instances"
resdir="temp"
mkdir -p $resdir

header="map,inst,status,tsp,tour"
res="${resdir}/unsafe.log"
echo $header > $res
for i in `seq 0 99`; do
	cmd="./build/unsafe -m ${map}  -i ${scendir}/random-100-12-${i}.json -o $resdir/test-${i}.out"
	eval $cmd >> $res
done


header="map,inst,expd,gen,cost,runtime,dijtime,tsptime,searchtime,status"
res="${resdir}/mla.log"
echo $header > $res
for i in `seq 0 99`; do
	cmd="./build/run_cmp -m ${map}  -i ${scendir}/random-100-12-${i}.json -o $resdir/test-${i}.out"
	eval $cmd >> $res
done

header="map,inst,n_gen,n_expd,rt_init,rt_search,rt_tot,cost,n_pruned,n_heur"
res="${resdir}/ours.log"
echo $header > $res
for i in `seq 0 99`; do
	cmd="./build/api -m ${map}  -i ${scendir}/random-100-12-${i}.json -o $resdir/test-${i}.out"
	eval $cmd >> $res
done
