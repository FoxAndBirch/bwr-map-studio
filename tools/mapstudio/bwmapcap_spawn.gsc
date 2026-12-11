// Minimal standalone 1-bot spawn script for BWR Map Studio capture_root\ sandbox.
// Clears prematch wait and spawns 1 grounded test client in slot 0 so bwmapcap.dll
// can capture KIND_DUMP + KIND_MOVE with zero Bot Warfare dependency.

init()
{
    level thread bwmapcap_main();
}

bwmapcap_main()
{
    setDvar( "scr_game_graceperiod", 0 );
    setDvar( "scr_game_matchstarttime", 0 );
    setDvar( "scr_war_playerrespawndelay", 0 );
    setDvar( "scr_dm_playerrespawndelay", 0 );
    level.prematchPeriod = 0;
    level.prematchPeriodEnd = 0;

    waittillframeend;
    wait 0.25;

    bot = addTestClient();
    if ( !isDefined( bot ) )
    {
        wait 0.5;
        bot = addTestClient();
    }
    if ( !isDefined( bot ) )
        return;

    bot thread bwmapcap_spawn_bot();
}

bwmapcap_spawn_bot()
{
    self endon( "disconnect" );
    level endon( "game_ended" );

    // Wait briefly for stock _menus::onPlayerConnect to initialize menu handlers.
    wait 0.25;

    menu_team = "team_marinesopfor";
    if ( isDefined( game ) && isDefined( game[ "menu_team" ] ) )
        menu_team = game[ "menu_team" ];

    menu_class = "changeclass";
    if ( isDefined( game ) && isDefined( game[ "menu_changeclass" ] ) )
        menu_class = game[ "menu_changeclass" ];

    for ( attempt = 0; attempt < 20; attempt++ )
    {
        if ( isDefined( self.sessionstate ) && self.sessionstate == "playing" && isAlive( self ) )
            break;

        self notify( "menuresponse", menu_team, "autoassign" );
        wait 0.15;
        self notify( "menuresponse", menu_class, "class0" );
        wait 0.15;
        if ( !isDefined( self.sessionstate ) || self.sessionstate != "playing" )
        {
            self notify( "menuresponse", menu_class, "class1" );
            wait 0.20;
        }
    }

    // Freeze controls once grounded so the template stays cleanly on ground for bwmapcap.dll.
    for ( t = 0; t < 40; t++ )
    {
        if ( isAlive( self ) && self isOnGround() )
        {
            self freezeControls( true );
            break;
        }
        wait 0.05;
    }
}
