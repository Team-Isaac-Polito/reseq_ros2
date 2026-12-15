#!/usr/bin/env bash
# Run on the Mac. Move every finished batch (folder with a COMPLETE file) from the VM buffer
# to the HPC through a pipe (nothing is written on the Mac), verify, then delete it on the VM.
# Verified means: same number of files and same total size on both sides.
set -u
VM="${VM:?set VM to the VM login, user@host}"
HPC="${HPC:?set HPC to the HPC login, user@host}"
SSH="ssh -o BatchMode=yes"

stats_command='find . -type f | wc -l; find . -type f -printf "%s\n" | awk "{s+=\$1} END{print s}"'

batches=$($SSH "$VM" 'cd ~/arm_buffer && for d in */; do if [ -e "$d/COMPLETE" ]; then echo "${d%/}"; fi; done')
for batch in $batches; do
  $SSH "$VM" "tar -C ~/arm_buffer -cf - $batch" \
    | $SSH "$HPC" "mkdir -p ~/arm_finetune/raw && tar -C ~/arm_finetune/raw -xf -"
  vm_stats=$($SSH "$VM" "cd ~/arm_buffer/$batch && $stats_command" | tail -2)
  hpc_stats=$($SSH "$HPC" "cd ~/arm_finetune/raw/$batch && $stats_command" | tail -2)
  if [ "$vm_stats" = "$hpc_stats" ] && [ -n "$vm_stats" ]; then
    $SSH "$VM" "rm -rf ~/arm_buffer/$batch"
    echo "shipped $batch: $(echo $vm_stats | tr '\n' ' ') (files, bytes), deleted on the VM"
  else
    echo "MISMATCH for $batch: VM [$vm_stats] HPC [$hpc_stats]; kept on the VM"
  fi
done
